#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "fidelity.h"
#include "bus_model.h"
#include "emu.h"
#include "cpu.h"

/* Physical page attribute table: 32-bit physical space, 1 MiB bytes
 * (1 byte per 4 KiB page; covers SDRAM 0x10000000, SRAM 0xA4000000 and
 * MMIO/ROM addresses without special-case holes). */
#define BUS_PAGE_SHIFT 12
#define BUS_MAX_PAGES  (1u << (32 - BUS_PAGE_SHIFT))
#define BUS_MAP_VALID  0x01u
#define BUS_MAP_CACHE  0x02u
#define BUS_MAP_BUF    0x04u

#define BUS_MAX_WAYS   8
#define BUS_MAX_SETS   128
#define BUS_MAX_TAG    (1u << 27)
#define BUS_IMAX_WAYS  8
#define BUS_IMAX_SETS  256

static uint8_t bus_phys_map[BUS_MAX_PAGES];
static uint8_t bus_va_map[BUS_MAX_PAGES];
/* Per-4KiB-page 4 nibbles of attributes for 1KiB fine/tiny VA subpages. */
static uint16_t bus_va_sub[BUS_MAX_PAGES];
static uint8_t bus_default_attr = BUS_MAP_VALID;

static uint32_t bus_tag[BUS_MAX_WAYS][BUS_MAX_SETS];
static uint8_t  bus_valid[BUS_MAX_WAYS][BUS_MAX_SETS];
static uint8_t  bus_dirty[BUS_MAX_WAYS][BUS_MAX_SETS];
static uint32_t bus_age[BUS_MAX_WAYS][BUS_MAX_SETS];
static uint32_t bus_clock;

/* Instruction cache tags (VIVT MVA).  I-cache is read-only, never dirty. */
static uint32_t ibus_tag[BUS_IMAX_WAYS][BUS_IMAX_SETS];
static uint8_t  ibus_valid[BUS_IMAX_WAYS][BUS_IMAX_SETS];
static uint32_t ibus_age[BUS_IMAX_WAYS][BUS_IMAX_SETS];
static uint32_t ibus_clock;

/* Statistics exposed in the fidelity snapshot / calibration traces. */
static uint64_t bus_hits, bus_misses, bus_line_fills;
static uint64_t bus_uncached_reads, bus_uncached_writes;
static uint64_t bus_cacheable_reads, bus_cacheable_writes;
static uint64_t bus_write_throughs, bus_dirty_writebacks;
static uint64_t bus_fill_cycles_total, bus_writeback_cycles_total,
                bus_write_through_cycles_total,
                bus_uncached_read_cycles_total, bus_uncached_write_cycles_total;
static uint64_t ibus_hits, ibus_misses, ibus_line_fills;
static uint64_t ibus_fill_cycles_total;

/* Per-line physical base address captured at cache fill, used as the target
 * of dirty write-back transactions and PA-based read hazards. */
static uint32_t bus_line_pa[BUS_MAX_WAYS][BUS_MAX_SETS];

/* ARM926EJ-S write buffer FIFO + single external BIU timeline.
 * State/timing-only: backing memory is coherent, so entries record address,
 * width, kind and external-bus completion deadline (virtual CPU cycles). */
#define BUS_WB_KIND_STORE     1u
#define BUS_WB_KIND_WRITEBACK 2u
/* Cacheable WB no-write-allocate STM line segment burst transaction
 * (width = segment bytes, value = first word, state/timing only). */
#define BUS_WB_KIND_STM       3u
/* Maximum remaining external-bus deadline horizon accepted in persisted
 * state (must stay within the signed cycle_count_delta stall range). */
#define BUS_WBUF_DUE_MAX      0x7FFFFFFFULL
typedef struct bus_wbuf_entry {
    uint32_t pa;
    uint32_t mva;
    uint32_t width;    /* bytes: 1/2/4 for stores, line bytes for writeback */
    uint32_t value;    /* store data (state only; memory stays coherent) */
    uint8_t  kind;
    uint8_t  pad[3];
    uint64_t due;      /* absolute virtual CPU cycle completion deadline */
} bus_wbuf_entry_t;

static bus_wbuf_entry_t bus_wbuf_q[FIDELITY_BUS_WBUF_MAX];
static uint32_t bus_wbuf_count;
static uint64_t bus_biu_free_at;
static uint64_t bus_clock_cycles;
static uint64_t bus_wbuf_queued, bus_wbuf_stores, bus_wbuf_writebacks;
static uint64_t bus_wbuf_completed, bus_wbuf_full_stalls;
static uint64_t bus_wbuf_read_conflicts, bus_wbuf_drain_ops;
static uint64_t bus_wbuf_wait_cycles;
/* LDM/STM external burst transactions (non-cacheable memory). */
static uint64_t bus_burst_txns, bus_burst_words, bus_burst_cycles_total;
static uint32_t bus_multi_remaining;
static uint32_t bus_multi_next_mva;
static int bus_multi_write;
static uint64_t bus_multi_cycles_left;
static uint32_t bus_multi_setup_cycles;
static uint32_t bus_multi_word_cycles;
static int bus_multi_started;
/* Cacheable LDM/STM context: per-register sequential cache beats after the
 * first (LDM read beats; STM write beats only on WB cache hits). */
static int bus_multi_cacheable;
static uint32_t bus_multi_index;
static uint32_t bus_multi_start_phys;
/* Cacheable WB STM cold line-segment accumulator: segment service is
 * settled once when the line changes or the STM ends/aborts. */
static int bus_multi_seg_active;
static int bus_multi_seg_allow_wbuf;
static int bus_multi_seg_can_enqueue;
static uint32_t bus_multi_seg_line;
static uint32_t bus_multi_seg_words;
static uint32_t bus_multi_seg_pa;
static uint32_t bus_multi_seg_mva;
static uint32_t bus_multi_seg_value;
/* Non-cacheable STM write burst: deferred settlement so the non-linear
 * 8/4/single-word cost charges only completed words on abort/mismatch. */
static int bus_multi_stm_deferred;
static uint32_t bus_multi_stm_count;
static uint32_t bus_multi_stm_done;
static int bus_multi_stm_settled;

/* Platform RAM/ROM ranges (set by mem.c).  Empty = unconfigured (legacy). */
#define BUS_MAX_RAM_RANGES 8u
static uint32_t bus_ram_base[BUS_MAX_RAM_RANGES];
static uint32_t bus_ram_size[BUS_MAX_RAM_RANGES];
static uint32_t bus_ram_range_count;

void fidelity_bus_clear_ram_ranges(void)
{
    bus_ram_range_count = 0;
}

void fidelity_bus_add_ram_range(uint32_t base, uint32_t size)
{
    if (!size || bus_ram_range_count >= BUS_MAX_RAM_RANGES)
        return;
    bus_ram_base[bus_ram_range_count] = base;
    bus_ram_size[bus_ram_range_count] = size;
    bus_ram_range_count++;
}

static int bus_addr_in_ram(uint32_t addr, uint32_t size)
{
    if (!bus_ram_range_count)
        return 1;
    uint64_t lo_req = addr;
    uint64_t hi_req = lo_req + size;
    for (uint32_t i = 0; i < bus_ram_range_count; i++) {
        uint64_t lo = bus_ram_base[i];
        uint64_t hi = lo + bus_ram_size[i];
        if (lo_req >= lo && hi_req <= hi)
            return 1;
    }
    return 0;
}

extern uint64_t sched_cpu_time_now(void);
#if defined(__GNUC__)
/* Standalone white-box builds link bus_model.c without schedule.c; the
 * emulator's schedule.c provides the strong symbol. */
__attribute__((weak)) uint64_t sched_cpu_time_now(void) { return 0; }
#endif

static void bus_add_cycles(uint64_t cycles);

static uint32_t bus_wbuf_depth(void)
{
    uint32_t d = fb_fidelity.bus_write_buffer_depth;
    if (!fb_fidelity.bus_model || !d || d > FIDELITY_BUS_WBUF_MAX)
        return 0;
    return d;
}

static uint64_t bus_now(void)
{
    uint64_t raw = sched_cpu_time_now();
    if (raw > bus_clock_cycles)
        bus_clock_cycles = raw;
    return bus_clock_cycles;
}

static uint64_t bus_scale_cycles(uint64_t t, uint32_t old_rate,
                                 uint32_t new_rate)
{
    if (!t || !old_rate || !new_rate || old_rate == new_rate)
        return t;
    return (t / old_rate) * new_rate +
           ((t % old_rate) * (uint64_t)new_rate + old_rate / 2u) / old_rate;
}

static void bus_wbuf_pop(void)
{
    if (!bus_wbuf_count)
        return;
    if (bus_wbuf_count > 1)
        memmove(&bus_wbuf_q[0], &bus_wbuf_q[1],
                (bus_wbuf_count - 1) * sizeof(bus_wbuf_q[0]));
    bus_wbuf_count--;
    memset(&bus_wbuf_q[bus_wbuf_count], 0, sizeof(bus_wbuf_q[0]));
    bus_wbuf_completed++;
}

static void bus_wbuf_advance(uint64_t now)
{
    if (!bus_wbuf_depth())
        return;
    while (bus_wbuf_count && bus_wbuf_q[0].due <= now)
        bus_wbuf_pop();
}

static uint64_t bus_wbuf_enqueue(const bus_wbuf_entry_t *e, uint32_t cycles,
                                 uint64_t now)
{
    uint32_t depth = bus_wbuf_depth();
    if (!depth)
        return now;
    bus_wbuf_advance(now);
    while (bus_wbuf_count >= depth) {
        uint64_t hdue = bus_wbuf_q[0].due;
        uint64_t wait = hdue > now ? hdue - now : 0;
        if (!wait) {
            /* Defensive: stale due; force progress. */
            bus_wbuf_pop();
            break;
        }
        bus_add_cycles(wait);
        bus_wbuf_wait_cycles += wait;
        bus_wbuf_full_stalls++;
        now += wait;
        bus_wbuf_advance(now);
    }
    uint64_t start = bus_biu_free_at > now ? bus_biu_free_at : now;
    bus_wbuf_q[bus_wbuf_count] = *e;
    bus_wbuf_q[bus_wbuf_count].due = start + cycles;
    bus_wbuf_count++;
    bus_biu_free_at = start + cycles;
    bus_wbuf_queued++;
    if (e->kind == BUS_WB_KIND_STORE || e->kind == BUS_WB_KIND_STM)
        bus_wbuf_stores++;
    else if (e->kind == BUS_WB_KIND_WRITEBACK)
        bus_wbuf_writebacks++;
    return now;
}

static int bus_range_overlap(uint32_t a, uint32_t alen,
                             uint32_t b, uint32_t blen)
{
    return (uint64_t)a < (uint64_t)b + blen &&
           (uint64_t)b < (uint64_t)a + alen;
}

/* Captured write-buffer store data is state-only; normalize to the access
 * width so snapshot save/load enforce the same value domain as the CPU
 * store path (P3 round17 audit). */
static uint32_t bus_norm_store_value(uint32_t value, uint32_t width)
{
    if (width == 1u)
        return value & 0xFFu;
    if (width == 2u)
        return value & 0xFFFFu;
    return value;
}

static uint64_t bus_wbuf_conflict(uint32_t pa, uint32_t width, uint64_t now)
{
    if (!bus_wbuf_depth())
        return now;
    bus_wbuf_advance(now);
    int last = -1;
    for (uint32_t i = 0; i < bus_wbuf_count; i++) {
        if (bus_range_overlap(pa, width, bus_wbuf_q[i].pa,
                              bus_wbuf_q[i].width))
            last = (int)i;
    }
    if (last < 0)
        return now;
    uint64_t due = bus_wbuf_q[last].due;
    if (due > now) {
        uint64_t wait = due - now;
        bus_add_cycles(wait);
        bus_wbuf_wait_cycles += wait;
        now = due;
    }
    bus_wbuf_read_conflicts++;
    bus_wbuf_advance(now);
    return now;
}

/* Synchronous external-bus transaction (line fill, uncached read/write,
 * write-through, MMIO).  With the write buffer enabled the shared BIU waits
 * for earlier queued transactions, then occupies the bus for `cycles`. */
static uint64_t bus_external_sync(uint32_t cycles, uint64_t now)
{
    if (!bus_wbuf_depth()) {
        bus_add_cycles(cycles);
        return now + cycles;
    }
    bus_wbuf_advance(now);
    if (bus_biu_free_at > now) {
        uint64_t wait = bus_biu_free_at - now;
        bus_add_cycles(wait);
        bus_wbuf_wait_cycles += wait;
        now += wait;
        bus_wbuf_advance(now);
    }
    bus_add_cycles(cycles);
    now += cycles;
    bus_biu_free_at = now;
    return now;
}

void fidelity_bus_write_buffer_drain(void)
{
    if (!bus_wbuf_depth())
        return;
    uint64_t now = bus_now();
    bus_wbuf_advance(now);
    if (bus_wbuf_count) {
        uint64_t target = bus_biu_free_at;
        if (bus_wbuf_count && bus_wbuf_q[bus_wbuf_count - 1].due > target)
            target = bus_wbuf_q[bus_wbuf_count - 1].due;
        if (target > now) {
            uint64_t wait = target - now;
            bus_add_cycles(wait);
            bus_wbuf_wait_cycles += wait;
            now = target;
        }
        bus_wbuf_advance(now);
        /* Defensive: if anything remains due to clock math, complete it. */
        while (bus_wbuf_count)
            bus_wbuf_pop();
        if (bus_biu_free_at < now)
            bus_biu_free_at = now;
    }
    bus_wbuf_drain_ops++;
}

uint32_t fidelity_bus_write_buffer_pending(void)
{
    if (!bus_wbuf_depth())
        return 0;
    uint64_t now = bus_now();
    uint32_t n = 0;
    for (uint32_t i = 0; i < bus_wbuf_count; i++)
        if (bus_wbuf_q[i].due > now)
            n++;
    return n;
}

void fidelity_bus_scheduler_sync(void)
{
    if (!bus_wbuf_depth())
        return;
    bus_wbuf_advance(bus_now());
}

void fidelity_bus_time_rescale(uint32_t old_rate, uint32_t new_rate)
{
    if (!old_rate || !new_rate || old_rate == new_rate)
        return;
    bus_clock_cycles = bus_scale_cycles(bus_clock_cycles, old_rate, new_rate);
    bus_biu_free_at = bus_scale_cycles(bus_biu_free_at, old_rate, new_rate);
    for (uint32_t i = 0; i < bus_wbuf_count; i++)
        bus_wbuf_q[i].due = bus_scale_cycles(bus_wbuf_q[i].due,
                                             old_rate, new_rate);
}

static uint32_t bus_line_words(void)
{
    uint32_t w = fb_fidelity.bus_line_words;
    if (!w || w > 64)
        w = 8; /* ARM926EJ-S: 8-word (32-byte) cache line */
    return w;
}

static uint32_t bus_sets(void)
{
    uint32_t s = fb_fidelity.bus_cache_sets;
    if (!s || s > BUS_MAX_SETS || (s & (s - 1)))
        s = 64; /* 8 KiB / 4-way / 32 B = 64 sets */
    return s;
}

static uint32_t bus_ways(void)
{
    uint32_t w = fb_fidelity.bus_cache_ways;
    if (!w || w > BUS_MAX_WAYS || (w & (w - 1)))
        w = 4;
    return w;
}

static uint32_t bus_icache_line_words(void)
{
    uint32_t w = fb_fidelity.bus_icache_line_words;
    if (!w || w > 64)
        w = 8;
    return w;
}

static uint32_t bus_icache_sets(void)
{
    uint32_t s = fb_fidelity.bus_icache_sets;
    if (!s || s > BUS_IMAX_SETS || (s & (s - 1)))
        s = 128;
    return s;
}

static uint32_t bus_icache_ways(void)
{
    uint32_t w = fb_fidelity.bus_icache_ways;
    if (!w || w > BUS_IMAX_WAYS || (w & (w - 1)))
        w = 4;
    return w;
}

void fidelity_bus_reset(void)
{
    memset(bus_phys_map, 0, sizeof(bus_phys_map));
    memset(bus_va_map, 0, sizeof(bus_va_map));
    memset(bus_va_sub, 0, sizeof(bus_va_sub));
    bus_default_attr = BUS_MAP_VALID;
    bus_clock = 0;
    bus_hits = bus_misses = bus_line_fills = 0;
    bus_uncached_reads = bus_uncached_writes = 0;
    bus_cacheable_reads = bus_cacheable_writes = 0;
    bus_write_throughs = bus_dirty_writebacks = 0;
    bus_fill_cycles_total = bus_writeback_cycles_total =
        bus_write_through_cycles_total =
        bus_uncached_read_cycles_total = bus_uncached_write_cycles_total = 0;
    ibus_hits = ibus_misses = ibus_line_fills = ibus_fill_cycles_total = 0;
    memset(bus_line_pa, 0, sizeof(bus_line_pa));
    memset(bus_wbuf_q, 0, sizeof(bus_wbuf_q));
    bus_wbuf_count = 0;
    bus_biu_free_at = 0;
    bus_clock_cycles = 0;
    bus_wbuf_queued = bus_wbuf_stores = bus_wbuf_writebacks = 0;
    bus_wbuf_completed = bus_wbuf_full_stalls = 0;
    bus_wbuf_read_conflicts = bus_wbuf_drain_ops = 0;
    bus_wbuf_wait_cycles = 0;
    bus_burst_txns = bus_burst_words = bus_burst_cycles_total = 0;
    bus_multi_remaining = 0;
    bus_multi_next_mva = 0;
    bus_multi_write = 0;
    bus_multi_cycles_left = 0;
    bus_multi_setup_cycles = 0;
    bus_multi_word_cycles = 0;
    bus_multi_started = 0;
    bus_multi_cacheable = 0;
    bus_multi_index = 0;
    bus_multi_start_phys = 0;
    bus_multi_seg_active = 0;
    bus_multi_seg_allow_wbuf = 0;
    bus_multi_seg_can_enqueue = 0;
    bus_multi_seg_line = 0;
    bus_multi_seg_words = 0;
    bus_multi_seg_pa = 0;
    bus_multi_seg_mva = 0;
    bus_multi_seg_value = 0;
    bus_multi_stm_deferred = 0;
    bus_multi_stm_count = 0;
    bus_multi_stm_done = 0;
    bus_multi_stm_settled = 0;
    fidelity_bus_cache_invalidate();
    fidelity_bus_icache_invalidate();
}

void fidelity_bus_mmu_clear(void)
{
    memset(bus_phys_map, 0, sizeof(bus_phys_map));
    memset(bus_va_map, 0, sizeof(bus_va_map));
    memset(bus_va_sub, 0, sizeof(bus_va_sub));
}

void fidelity_bus_mmu_set_default(int cacheable, int bufferable)
{
    bus_default_attr = BUS_MAP_VALID |
                       (cacheable ? BUS_MAP_CACHE : 0) |
                       (bufferable ? BUS_MAP_BUF : 0);
}

static void bus_map_table(uint8_t *map, uint32_t addr, uint32_t size,
                          int cacheable, int bufferable)
{
    if (!size)
        return;
    uint64_t first = addr >> BUS_PAGE_SHIFT;
    uint64_t last = ((uint64_t)addr + size - 1u) >> BUS_PAGE_SHIFT;
    if (last >= BUS_MAX_PAGES)
        last = BUS_MAX_PAGES - 1u;
    if (first >= BUS_MAX_PAGES)
        return;
    uint8_t attr = BUS_MAP_VALID |
                   (cacheable ? BUS_MAP_CACHE : 0) |
                   (bufferable ? BUS_MAP_BUF : 0);
    for (uint32_t p = (uint32_t)first; p <= (uint32_t)last; p++)
        map[p] = attr;
}

void fidelity_bus_mmu_map(uint32_t phys, uint32_t size,
                          int cacheable, int bufferable)
{
    bus_map_table(bus_phys_map, phys, size, cacheable, bufferable);
}

void fidelity_bus_mmu_map_va(uint32_t va, uint32_t size,
                             int cacheable, int bufferable)
{
    /* VIVT model: attributes are keyed by VA (MVA), not by PA, so two VAs
     * aliasing one PA may carry different cache policies. */
    if (!size)
        return;
    if (size < 0x1000u) {
        /* Propagate small mappings at 1KiB subpage granularity. */
        uint64_t start = va >> 10;
        uint64_t end = ((uint64_t)va + size - 1u) >> 10;
        uint8_t attr = BUS_MAP_VALID |
                       (cacheable ? BUS_MAP_CACHE : 0) |
                       (bufferable ? BUS_MAP_BUF : 0);
        for (uint64_t p = start; p <= end && p < (BUS_MAX_PAGES * 4ull); p++) {
            uint32_t page = (uint32_t)(p >> 2);
            uint32_t sub = (uint32_t)(p & 3);
            uint16_t shift = sub * 4;
            bus_va_sub[page] = (uint16_t)((bus_va_sub[page] & ~(0xFu << shift)) |
                                          ((uint16_t)attr << shift));
        }
        return;
    }
    bus_map_table(bus_va_map, va, size, cacheable, bufferable);
    /* A 4KiB-or-larger remap supersedes any stale 1KiB subpage entries in
     * the touched pages; subpage lookup has higher precedence. */
    uint64_t first = (uint64_t)va >> BUS_PAGE_SHIFT;
    uint64_t last = ((uint64_t)va + size - 1u) >> BUS_PAGE_SHIFT;
    if (last >= BUS_MAX_PAGES)
        last = BUS_MAX_PAGES - 1u;
    if (first < BUS_MAX_PAGES) {
        for (uint32_t p = (uint32_t)first; p <= (uint32_t)last; p++)
            bus_va_sub[p] = 0;
    }
}

void fidelity_bus_mmu_map_va_1k(uint32_t va, int cacheable, int bufferable)
{
    uint32_t p = va >> 10;
    if (p >= BUS_MAX_PAGES * 4u)
        return;
    uint32_t page = p >> 2;
    uint32_t sub = p & 3;
    uint16_t shift = sub * 4;
    uint8_t attr = BUS_MAP_VALID |
                   (cacheable ? BUS_MAP_CACHE : 0) |
                   (bufferable ? BUS_MAP_BUF : 0);
    bus_va_sub[page] = (uint16_t)((bus_va_sub[page] & ~(0xFu << shift)) |
                                  ((uint16_t)attr << shift));
}

void fidelity_bus_cache_invalidate(void)
{
    memset(bus_valid, 0, sizeof(bus_valid));
    memset(bus_dirty, 0, sizeof(bus_dirty));
    memset(bus_tag, 0, sizeof(bus_tag));
    memset(bus_age, 0, sizeof(bus_age));
}

void fidelity_bus_icache_invalidate(void)
{
    memset(ibus_valid, 0, sizeof(ibus_valid));
    memset(ibus_tag, 0, sizeof(ibus_tag));
    memset(ibus_age, 0, sizeof(ibus_age));
    ibus_clock = 0;
}

void fidelity_bus_icache_invalidate_line(uint32_t mva)
{
    if (!fb_fidelity.bus_model) return;
    uint32_t line_bytes = bus_icache_line_words() * 4u;
    uint32_t sets = bus_icache_sets();
    uint32_t ways = bus_icache_ways();
    uint32_t tag = mva / line_bytes;
    uint32_t idx = tag % sets;
    for (uint32_t w = 0; w < ways; w++) {
        if (ibus_valid[w][idx] && ibus_tag[w][idx] == tag)
            ibus_valid[w][idx] = 0;
    }
}

static void bus_add_cycles(uint64_t cycles);

static int bus_find_line(uint32_t mva, uint32_t *p_way, uint32_t *p_idx, uint32_t *p_tag)
{
    uint32_t line_words = bus_line_words();
    uint32_t line_bytes = line_words * 4u;
    uint32_t sets = bus_sets();
    uint32_t ways = bus_ways();
    /* VIVT: tag/index use MVA; cacheability uses MVA attributes. */
    uint32_t tag = mva / line_bytes;
    uint32_t idx = tag % sets;
    for (uint32_t w = 0; w < ways; w++) {
        if (bus_valid[w][idx] && bus_tag[w][idx] == tag) {
            if (p_way) *p_way = w;
            if (p_idx) *p_idx = idx;
            if (p_tag) *p_tag = tag;
            return 1;
        }
    }
    return 0;
}

static void bus_writeback_line(uint32_t w, uint32_t idx)
{
    uint32_t cycles = fb_fidelity.bus_line_writeback_cycles;
    uint32_t line_bytes = bus_line_words() * 4u;
    bus_dirty_writebacks++;
    bus_writeback_cycles_total += cycles;
    bus_dirty[w][idx] = 0;
    if (bus_wbuf_depth() && (arm.control & 1) && (arm.control & 8)) {
        bus_wbuf_entry_t e;
        memset(&e, 0, sizeof(e));
        e.pa = bus_line_pa[w][idx];
        e.mva = bus_tag[w][idx] * line_bytes;
        e.width = line_bytes;
        e.kind = BUS_WB_KIND_WRITEBACK;
        uint64_t now = bus_now();
        (void)bus_wbuf_enqueue(&e, cycles, now);
    } else if (bus_wbuf_depth()) {
        uint64_t now = bus_now();
        (void)bus_external_sync(cycles, now);
    } else {
        bus_add_cycles(cycles);
    }
}

void fidelity_bus_cache_invalidate_line(uint32_t mva)
{
    if (!fb_fidelity.bus_model) return;
    uint32_t w, idx;
    if (bus_find_line(mva, &w, &idx, NULL)) {
        bus_valid[w][idx] = 0;
        bus_dirty[w][idx] = 0;
    }
}

void fidelity_bus_cache_clean_line(uint32_t mva)
{
    if (!fb_fidelity.bus_model) return;
    uint32_t w, idx;
    if (bus_find_line(mva, &w, &idx, NULL) && bus_dirty[w][idx])
        bus_writeback_line(w, idx);
}

void fidelity_bus_cache_clean_invalidate_line(uint32_t mva)
{
    if (!fb_fidelity.bus_model) return;
    uint32_t w, idx;
    if (bus_find_line(mva, &w, &idx, NULL)) {
        if (bus_dirty[w][idx])
            bus_writeback_line(w, idx);
        bus_valid[w][idx] = 0;
    }
}

static int bus_any_dirty(void)
{
    uint32_t ways = bus_ways(), sets = bus_sets();
    for (uint32_t w = 0; w < ways; w++)
        for (uint32_t s = 0; s < sets; s++)
            if (bus_valid[w][s] && bus_dirty[w][s])
                return 1;
    return 0;
}

static int bus_any_valid(void)
{
    uint32_t ways = bus_ways(), sets = bus_sets();
    for (uint32_t w = 0; w < ways; w++)
        for (uint32_t s = 0; s < sets; s++)
            if (bus_valid[w][s])
                return 1;
    return 0;
}

uint32_t fidelity_bus_cache_test_clean(int invalidate)
{
    if (!fb_fidelity.bus_model)
        return 1u << 30;
    uint32_t ways = bus_ways(), sets = bus_sets();
    if (invalidate) {
        /* Test, clean, and invalidate: process one valid line per call;
         * clean dirty line then invalidate. Return bit30=1 when all valid
         * lines (clean or dirty) have been processed. */
        for (uint32_t w = 0; w < ways; w++) {
            for (uint32_t s = 0; s < sets; s++) {
                if (bus_valid[w][s]) {
                    if (bus_dirty[w][s])
                        bus_writeback_line(w, s);
                    bus_valid[w][s] = 0;
                    bus_dirty[w][s] = 0;
                    return bus_any_valid() ? 0 : (1u << 30);
                }
            }
        }
        return 1u << 30;
    }
    for (uint32_t w = 0; w < ways; w++) {
        for (uint32_t s = 0; s < sets; s++) {
            if (bus_valid[w][s] && bus_dirty[w][s]) {
                bus_writeback_line(w, s);
                return bus_any_dirty() ? 0 : (1u << 30);
            }
        }
    }
    return 1u << 30;
}

void fidelity_bus_cache_clean(void)
{
    if (!fb_fidelity.bus_model)
        return;
    uint32_t ways = bus_ways();
    uint32_t sets = bus_sets();
    for (uint32_t w = 0; w < ways; w++) {
        for (uint32_t s = 0; s < sets; s++) {
            if (bus_valid[w][s] && bus_dirty[w][s])
                bus_writeback_line(w, s);
        }
    }
}

static void bus_add_cycles(uint64_t cycles)
{
    if (!cycles)
        return;
    if (cycles > 0x7fffffffULL)
        cycles = 0x7fffffffULL;
    cycle_count_delta += (int)cycles;
    bus_clock_cycles += cycles;
}

/* Cacheable load-hit service time: legacy base cost plus width-specific
 * increment (real membench45 v2/v3 shows half/byte loads slower than word
 * loads on cached reads).  Cached scalar stores keep the legacy base only;
 * warm STM hits add cacheable multi beats separately. */
static uint32_t bus_read_hit_cycles(uint32_t width)
{
    uint32_t extra;
    switch (width) {
        case 1: extra = fb_fidelity.bus_cache_hit_byte_cycles; break;
        case 2: extra = fb_fidelity.bus_cache_hit_half_cycles; break;
        default: extra = fb_fidelity.bus_cache_hit_word_cycles; break;
    }
    uint64_t total = (uint64_t)fb_fidelity.bus_cache_hit_cycles + extra;
    return total > 0x7fffffffULL ? 0x7fffffffu : (uint32_t)total;
}

static uint8_t bus_lookup_attr(uint32_t phys, uint32_t mva, int use_va)
{
    if (use_va) {
        uint32_t sp = mva >> 10;
        uint32_t spage = sp >> 2;
        uint8_t sattr = 0;
        if (spage < BUS_MAX_PAGES) {
            uint16_t v = bus_va_sub[spage];
            sattr = (uint8_t)((v >> ((sp & 3) * 4)) & 0xF);
        }
        if (sattr & BUS_MAP_VALID)
            return sattr;
        uint32_t vpage = mva >> BUS_PAGE_SHIFT;
        if (vpage < BUS_MAX_PAGES && (bus_va_map[vpage] & BUS_MAP_VALID))
            return bus_va_map[vpage];
    }
    uint32_t ppage = phys >> BUS_PAGE_SHIFT;
    if (ppage < BUS_MAX_PAGES && (bus_phys_map[ppage] & BUS_MAP_VALID))
        return bus_phys_map[ppage];
    return bus_default_attr;
}

/* STM write burst decomposition (membench47 v1): an 8-word line/full batch
 * costs bus_stm_line_cycles; otherwise one 4-word burst (if >=4 words)
 * costs bus_stm_burst_cycles and remaining words are scalar miss slots
 * (bus_cache_write_miss_cycles each).  Cacheable WB misses apply this per
 * 32 B line segment; uncached STM writes apply it to the register list and
 * add bus_stm_setup_cycles once per instruction. */
static uint64_t bus_stm_service_cycles(uint32_t words)
{
    uint64_t total = 0;
    uint32_t miss = fb_fidelity.bus_cache_write_miss_cycles;
    uint32_t burst = fb_fidelity.bus_stm_burst_cycles;
    uint32_t line = fb_fidelity.bus_stm_line_cycles;
    uint32_t rem = words;
    while (rem >= 8u) {
        total += line;
        rem -= 8u;
    }
    if (rem >= 4u) {
        total += burst;
        rem -= 4u;
    }
    total += (uint64_t)rem * miss;
    return total;
}

static uint32_t bus_clamp_cycles(uint64_t cycles)
{
    return cycles > 0x7fffffffULL ? 0x7fffffffu : (uint32_t)cycles;
}

static void bus_stm_seg_clear(void)
{
    bus_multi_seg_active = 0;
    bus_multi_seg_allow_wbuf = 0;
    bus_multi_seg_can_enqueue = 0;
    bus_multi_seg_line = 0;
    bus_multi_seg_words = 0;
    bus_multi_seg_pa = 0;
    bus_multi_seg_mva = 0;
    bus_multi_seg_value = 0;
}

/* Settle a completed cacheable WB STM cold line segment (words accumulated
 * in one 32 B line) into the shared write buffer or synchronous bus path. */
static void bus_stm_seg_flush(void)
{
    if (!bus_multi_seg_active || !bus_multi_seg_words) {
        bus_stm_seg_clear();
        return;
    }
    uint32_t words = bus_multi_seg_words;
    uint32_t cost = bus_clamp_cycles(bus_stm_service_cycles(words));
    int wbuf_on = bus_wbuf_depth() != 0;
    if (wbuf_on && bus_multi_seg_allow_wbuf &&
        bus_multi_seg_can_enqueue) {
        bus_wbuf_entry_t e;
        memset(&e, 0, sizeof(e));
        e.pa = bus_multi_seg_pa;
        e.mva = bus_multi_seg_mva;
        e.width = words * 4u;
        e.value = bus_multi_seg_value;
        e.kind = BUS_WB_KIND_STM;
        uint64_t now = bus_now();
        (void)bus_wbuf_enqueue(&e, cost, now);
    } else if (wbuf_on) {
        uint64_t now = bus_now();
        (void)bus_external_sync(cost, now);
    } else if (cost) {
        bus_add_cycles(cost);
    }
    bus_stm_seg_clear();
}

/* Settle completed words of a non-cacheable STM write burst.  Called at the
 * last word or from end/abort/mismatch; completed prefix cost is charged so
 * an exception mid-STM never charges unexecuted registers. */
static void bus_stm_deferred_settle(void)
{
    if (!bus_multi_stm_deferred || bus_multi_stm_settled ||
        !bus_multi_stm_done)
        return;
    uint64_t cyc64 = (uint64_t)fb_fidelity.bus_stm_setup_cycles +
                     bus_stm_service_cycles(bus_multi_stm_done);
    uint32_t cost = bus_clamp_cycles(cyc64);
    if (bus_wbuf_depth() != 0) {
        uint64_t now = bus_now();
        (void)bus_external_sync(cost, now);
    } else if (cost) {
        bus_add_cycles(cost);
    }
    bus_burst_cycles_total += cost;
    bus_uncached_write_cycles_total += cost;
    bus_multi_stm_settled = 1;
}

static void bus_multi_clear_context(void)
{
    bus_multi_remaining = 0;
    bus_multi_next_mva = 0;
    bus_multi_write = 0;
    bus_multi_cycles_left = 0;
    bus_multi_setup_cycles = 0;
    bus_multi_word_cycles = 0;
    bus_multi_started = 0;
    bus_multi_cacheable = 0;
    bus_multi_index = 0;
    bus_multi_start_phys = 0;
    bus_multi_stm_deferred = 0;
    bus_multi_stm_count = 0;
    bus_multi_stm_done = 0;
    bus_multi_stm_settled = 0;
}

FIDELITY_SYSVABI void fidelity_bus_burst_end(void)
{
    bus_stm_seg_flush();
    bus_stm_deferred_settle();
    bus_multi_clear_context();
}

FIDELITY_SYSVABI void fidelity_bus_burst_abort(void)
{
    fidelity_bus_burst_end();
}

FIDELITY_SYSVABI void fidelity_bus_burst_begin(uint32_t mva,
                                               uint32_t count_and_write)
{
    uint32_t count = count_and_write & 0x7fffffffu;
    int write = (count_and_write >> 31) != 0;
    /* Cancel any stale context before starting a new instruction's burst. */
    fidelity_bus_burst_end();
    if (!fb_fidelity.bus_model || !count || count > 16u)
        return;
    uint32_t min_words = fb_fidelity.bus_burst_min_words;
    uint64_t end64 = (uint64_t)mva + (uint64_t)count * 4u;
    if (end64 > 0x100000000ULL)
        return;
    uint32_t last = (uint32_t)(end64 - 1u);
    /* A burst must stay inside one 4 KiB page and have uniform attributes
     * for every word (1 KiB subpage attributes included); mixed C/B or
     * cache/MMIO crossings fall back to per-word modeling. */
    if ((mva >> BUS_PAGE_SHIFT) != (last >> BUS_PAGE_SHIFT))
        return;
    uint8_t attr = bus_lookup_attr(0, mva, 1);
    for (uint32_t i = 1; i < count; i++) {
        if (bus_lookup_attr(0, mva + 4u * i, 1) != attr)
            return;
    }
    int mmu_on = (arm.control & 1) != 0;
    int mem_cacheable = (attr & BUS_MAP_CACHE) != 0;
    int mem_bufferable = (attr & BUS_MAP_BUF) != 0;
    int cacheable = mmu_on && mem_cacheable && (arm.control & 4);
    if (cacheable) {
        /* Cacheable LDM reads (count >= bus_burst_min_words) and cacheable
         * STM writes (count >= 2; real membench46 warm STM2 already shows
         * base+1 beat) keep per-word cache/fill handling and track the
         * multi-register context so cached-hit beats after the first word
         * can be charged.  min_words=0 disables all multi-register modeling.
         * Cacheable WB write misses are no-write-allocate (no linefill). */
        int stm_ok = write && min_words != 0u && count >= 2u;
        int ldm_ok = !write && min_words != 0u && count >= min_words;
        if (stm_ok || ldm_ok) {
            bus_multi_cacheable = 1;
            bus_multi_index = 0;
            bus_multi_start_phys = 0;
            bus_multi_remaining = count;
            bus_multi_next_mva = mva;
            bus_multi_write = write;
            bus_stm_seg_clear();
            bus_multi_stm_deferred = 0;
        }
        return;
    }
    if (!min_words)
        return;
    if (write) {
        /* Non-cacheable STM write burst: real membench45/46/47 also measured
         * STM2/3, so any multi-register STM (count >= 2) uses the write
         * decomposition; an artificial count1 hook still follows min_words. */
        if (count < 2u && count < min_words)
            return;
    } else if (count < min_words) {
        return;
    }
    /* Bufferable STM with an active write buffer keeps per-word entries so
     * store data/FIFO ordering semantics stay intact. */
    if (write && mem_bufferable && mmu_on && (arm.control & 8) &&
        bus_wbuf_depth() != 0)
        return;
    if (write) {
        bus_multi_stm_deferred = 1;
        bus_multi_stm_count = count;
        bus_multi_stm_done = 0;
        bus_multi_stm_settled = 0;
        bus_multi_started = 0;
        bus_multi_remaining = count;
        bus_multi_next_mva = mva;
        bus_multi_write = 1;
        bus_multi_cacheable = 0;
        return;
    }
    uint32_t setup = fb_fidelity.bus_burst_setup_cycles;
    uint32_t word = fb_fidelity.bus_burst_word_cycles;
    uint64_t cyc64 = (uint64_t)setup + (uint64_t)word * count;
    bus_multi_cycles_left = cyc64 > 0x7fffffffULL ? 0x7fffffffu : cyc64;
    bus_multi_setup_cycles = setup;
    bus_multi_word_cycles = word;
    bus_multi_started = 0;
    bus_multi_remaining = count;
    bus_multi_next_mva = mva;
    bus_multi_write = write;
}

static int bus_icache_access_line(uint32_t mva)
{
    if (!fb_fidelity.bus_model)
        return 0;
    /* ARM926EJ-S: I-cache fetch requires MMU enabled (M=1) and I-cache
     * enabled (control bit 12); only cacheable translations allocate. */
    if (!(arm.control & 1) || !(arm.control & (1u << 12)))
        return 0;
    uint8_t attr = bus_lookup_attr(0, mva, 1);
    if (!(attr & BUS_MAP_CACHE))
        return 0;
    uint32_t line_bytes = bus_icache_line_words() * 4u;
    uint32_t sets = bus_icache_sets();
    uint32_t ways = bus_icache_ways();
    uint32_t tag = mva / line_bytes;
    uint32_t idx = tag % sets;
    ibus_clock++;
    uint32_t lru_way = 0, lru_age = 0xffffffffu;
    for (uint32_t w = 0; w < ways; w++) {
        if (ibus_valid[w][idx] && ibus_tag[w][idx] == tag) {
            ibus_hits++;
            ibus_age[w][idx] = ibus_clock;
            return 1;
        }
        if (!ibus_valid[w][idx]) {
            lru_way = w;
            lru_age = 0;
        } else if (ibus_age[w][idx] < lru_age) {
            lru_age = ibus_age[w][idx];
            lru_way = w;
        }
    }
    /* Miss: fetch one I-cache line through the same external linefill path
     * as the D-cache (8 words by default, ARM926 BIU). */
    ibus_misses++;
    ibus_line_fills++;
    ibus_valid[lru_way][idx] = 1;
    ibus_tag[lru_way][idx] = tag;
    ibus_age[lru_way][idx] = ibus_clock;
    uint32_t fill = fb_fidelity.bus_line_fill_cycles;
    ibus_fill_cycles_total += fill;
    if (bus_wbuf_depth()) {
        uint64_t now = bus_now();
        (void)bus_external_sync(fill, now);
    } else {
        bus_add_cycles(fill);
    }
    return 0;
}

int fidelity_bus_icache_access(uint32_t mva)
{
    return bus_icache_access_line(mva);
}

int fidelity_bus_icache_access_range(uint32_t mva_start, uint32_t mva_end)
{
    /* Fetch every distinct I-cache line intersecting [start, end); used for
     * a translated block entry (includes lines after an evicted line 0). */
    if (mva_end <= mva_start)
        return 0;
    uint32_t line_bytes = bus_icache_line_words() * 4u;
    uint32_t addr = mva_start;
    int all_hit = 1;
    while (addr < mva_end) {
        if (!bus_icache_access_line(addr))
            all_hit = 0;
        uint32_t next = (addr / line_bytes + 1u) * line_bytes;
        if (next <= addr)
            break;
        addr = next;
    }
    return all_hit;
}

static void bus_stm_cache_word(int hit, uint32_t phys, uint32_t mva,
                               uint32_t value, int allow_wbuf,
                               int can_enqueue, int last)
{
    uint32_t line_words = bus_line_words();
    uint32_t line_bytes = line_words * 4u;
    uint32_t line = line_bytes ? (mva & ~(line_bytes - 1u)) : mva;
    if (bus_multi_seg_active && bus_multi_seg_line != line)
        bus_stm_seg_flush();
    if (!hit) {
        if (!bus_multi_seg_active) {
            bus_multi_seg_active = 1;
            bus_multi_seg_allow_wbuf = allow_wbuf;
            bus_multi_seg_can_enqueue = can_enqueue;
            bus_multi_seg_line = line;
            bus_multi_seg_words = 0;
            bus_multi_seg_pa = phys;
            bus_multi_seg_mva = mva;
            bus_multi_seg_value = value;
        }
        bus_multi_seg_words++;
    } else if (bus_multi_seg_active) {
        bus_stm_seg_flush();
    }
    if (last)
        bus_stm_seg_flush();
}

static void bus_access_impl(uint32_t phys, uint32_t mva,
                            uint32_t width, int write, int use_va,
                            int allow_wbuf, uint32_t store_value)
{
    if (!fb_fidelity.bus_model)
        return;
    uint32_t multi_write_beat = 0;
    int stm_word_active = 0;
    int stm_word_last = 0;
    if (bus_multi_remaining) {
        int match = (width == 4u) && write == bus_multi_write &&
                    mva == bus_multi_next_mva;
        /* RAM/ROM eligibility is checked on the translated physical address
         * of the first word: MVA may be remapped (e.g. high VA -> SDRAM or
         * SDRAM-looking VA -> MMIO) and must not decide the range. */
        if (match && bus_multi_index == 0 &&
            !bus_addr_in_ram(phys, bus_multi_remaining * 4u))
            match = 0;
        if (match && bus_multi_index > 0) {
            if ((uint64_t)phys !=
                (uint64_t)bus_multi_start_phys + 4ULL * bus_multi_index)
                match = 0; /* physical discontinuity / alias: stop burst */
        }
        if (match) {
            uint32_t idx = bus_multi_index++;
            if (idx == 0)
                bus_multi_start_phys = phys;
            bus_multi_remaining--;
            bus_multi_next_mva += 4u;
            if (bus_multi_cacheable) {
                if (!write) {
                    uint32_t beat = (idx > 0)
                        ? fb_fidelity.bus_cache_ldm_beat_cycles : 0u;
                    if (!bus_multi_remaining)
                        fidelity_bus_burst_end();
                    if (beat)
                        bus_add_cycles(beat);
                } else {
                    /* Cacheable STM write: per-extra-register beats are
                     * charged on both hits and WB no-write-allocate misses;
                     * WB cold line segments are settled in the cache path. */
                    stm_word_active = 1;
                    stm_word_last = (bus_multi_remaining == 0);
                    if (idx > 0)
                        multi_write_beat =
                            fb_fidelity.bus_cache_ldm_beat_cycles;
                }
                /* Fall through to the normal cacheable path. */
            } else if (write && bus_multi_stm_deferred) {
                int first = !bus_multi_started;
                bus_multi_started = 1;
                bus_multi_stm_done++;
                if (first)
                    bus_burst_txns++;
                bus_burst_words++;
                bus_uncached_writes++;
                if (stm_word_last || !bus_multi_remaining) {
                    bus_stm_deferred_settle();
                    fidelity_bus_burst_end();
                }
                return;
            } else {
                int first = !bus_multi_started;
                uint64_t want = (first ? (uint64_t)bus_multi_setup_cycles : 0) +
                                (uint64_t)bus_multi_word_cycles;
                if (want > bus_multi_cycles_left)
                    want = bus_multi_cycles_left;
                bus_multi_cycles_left -= want;
                bus_multi_started = 1;
                if (want) {
                    if (bus_wbuf_depth() != 0) {
                        uint64_t now = bus_now();
                        (void)bus_external_sync((uint32_t)want, now);
                    } else {
                        bus_add_cycles(want);
                    }
                }
                if (write) {
                    bus_uncached_writes++;
                    bus_uncached_write_cycles_total += want;
                } else {
                    bus_uncached_reads++;
                    bus_uncached_read_cycles_total += want;
                }
                if (first)
                    bus_burst_txns++;
                bus_burst_words++;
                bus_burst_cycles_total += want;
                if (!bus_multi_remaining)
                    fidelity_bus_burst_end();
                return;
            }
        } else {
            /* Unexpected access order/width/address/physical alias: stop
             * suppressing.  Completed prefix/segment words are settled by
             * burst_end; this access and remaining words use per-word model. */
            fidelity_bus_burst_end();
        }
    }
    uint8_t attr = bus_lookup_attr(phys, mva, use_va);
    int mem_cacheable = (attr & BUS_MAP_CACHE) != 0;
    int mem_bufferable = (attr & BUS_MAP_BUF) != 0;
    int mmu_on = (arm.control & 1) != 0;
    /* ARM926EJ-S: no translation when MMU off.  D-cache enable C (bit2) gates
     * cacheable accesses; write buffer enable W (bit3) gates whether
     * bufferable writes may enter the write buffer.  W must NOT change a
     * cacheable C=1,B=1 line's write-back policy: with W=0 a write-back
     * cache still dirties the line and evictions wait synchronously. */
    int cacheable = mmu_on && mem_cacheable && (arm.control & 4);
    int wbuf_can_enqueue = bus_wbuf_depth() != 0 && mmu_on &&
                           (arm.control & 8) && mem_bufferable;
    int wbuf_on = bus_wbuf_depth() != 0;
    uint64_t now = wbuf_on ? bus_now() : 0;

    /* A load that overlaps an outstanding buffered write waits for that
     * transaction in FIFO order (conservative ordering; forwarding is not
     * assumed).  Backing memory stays coherent in this timing/state model. */
    if (wbuf_on && !write)
        now = bus_wbuf_conflict(phys, width ? width : 4u, now);

    if (!cacheable) {
        uint32_t cycles = write ? fb_fidelity.bus_uncached_write_cycles
                                : fb_fidelity.bus_uncached_read_cycles;
        if (write) {
            bus_uncached_writes++;
            bus_uncached_write_cycles_total += cycles;
            if (wbuf_on && allow_wbuf && wbuf_can_enqueue) {
                bus_wbuf_entry_t e;
                memset(&e, 0, sizeof(e));
                e.pa = phys;
                e.mva = mva;
                e.width = width ? width : 4u;
                e.value = bus_norm_store_value(store_value, e.width);
                e.kind = BUS_WB_KIND_STORE;
                (void)bus_wbuf_enqueue(&e, cycles, now);
            } else if (wbuf_on) {
                (void)bus_external_sync(cycles, now);
            } else {
                bus_add_cycles(cycles);
            }
        } else {
            bus_uncached_reads++;
            bus_uncached_read_cycles_total += cycles;
            if (wbuf_on)
                (void)bus_external_sync(cycles, now);
            else
                bus_add_cycles(cycles);
        }
        return;
    }

    uint32_t line_words = bus_line_words();
    uint32_t line_bytes = line_words * 4u;
    uint32_t sets = bus_sets();
    uint32_t ways = bus_ways();
    /* VIVT: tag/index use MVA; legacy physical wrapper uses PA. */
    uint32_t cache_addr = use_va ? mva : phys;
    uint32_t tag = cache_addr / line_bytes;
    uint32_t idx = tag % sets;
    uint32_t way, lru_way = 0, lru_age = 0xffffffffu;
    bus_clock++;

    /* ARMv5 C=1,B=0 is write-through (no dirty write-back); C=1,B=1 is
     * write-back.  Write-through stores always wait on the external bus;
     * write-back stores update the line and defer writeback to eviction or
     * an explicit clean operation (which enters the write buffer). */
    if (write && !mem_bufferable) {
        bus_cacheable_writes++;
        bus_write_throughs++;
        uint32_t cycles = fb_fidelity.bus_uncached_write_cycles;
        bus_write_through_cycles_total += cycles;
        if (wbuf_on)
            (void)bus_external_sync(cycles, now);
        else
            bus_add_cycles(cycles);
        for (way = 0; way < ways; way++) {
            if (bus_valid[way][idx] && bus_tag[way][idx] == tag) {
                bus_hits++;
                bus_age[way][idx] = bus_clock;
                if (fb_fidelity.bus_cache_hit_cycles)
                    bus_add_cycles(fb_fidelity.bus_cache_hit_cycles);
                if (stm_word_active && stm_word_last)
                    fidelity_bus_burst_end();
                return;
            }
        }
        bus_misses++; /* write-through no-write-allocate */
        if (stm_word_active && stm_word_last)
            fidelity_bus_burst_end();
        return;
    }

    /* WB cacheable STM: per-extra-register beat applies on hits and
     * no-write-allocate misses alike (membench47 warmline mixed data). */
    if (write && stm_word_active && multi_write_beat)
        bus_add_cycles(multi_write_beat);

    for (way = 0; way < ways; way++) {
        if (bus_valid[way][idx] && bus_tag[way][idx] == tag) {
            bus_hits++;
            bus_age[way][idx] = bus_clock;
            if (write) {
                bus_dirty[way][idx] = 1;
                bus_cacheable_writes++;
                /* Cached scalar store hits add only the legacy base cost;
                 * multi-register STM beats were already charged above. */
                bus_add_cycles(fb_fidelity.bus_cache_hit_cycles);
                if (stm_word_active) {
                    bus_stm_cache_word(1, phys, mva, store_value, allow_wbuf,
                                       wbuf_can_enqueue, stm_word_last);
                    if (stm_word_last)
                        fidelity_bus_burst_end();
                }
            } else {
                bus_cacheable_reads++;
                bus_add_cycles(bus_read_hit_cycles(width));
            }
            return;
        }
        if (!bus_valid[way][idx]) {
            lru_way = way;
            lru_age = 0;
        } else if (bus_age[way][idx] < lru_age) {
            lru_age = bus_age[way][idx];
            lru_way = way;
        }
    }

    /* Cacheable write-back write miss: no-write-allocate (real membench46
     * cold/warm data).  The line is not allocated/filled; the store goes to
     * the shared write buffer (or waits synchronously if depth=0) with
     * bus_cache_write_miss_cycles service per scalar word. */
    if (write) {
        bus_misses++;
        bus_cacheable_writes++;
        if (stm_word_active) {
            bus_stm_cache_word(0, phys, mva, store_value, allow_wbuf,
                               wbuf_can_enqueue, stm_word_last);
            if (stm_word_last)
                fidelity_bus_burst_end();
            return;
        }
        uint32_t miss_cycles = fb_fidelity.bus_cache_write_miss_cycles;
        if (wbuf_on && allow_wbuf && wbuf_can_enqueue) {
            bus_wbuf_entry_t e;
            memset(&e, 0, sizeof(e));
            e.pa = phys;
            e.mva = mva;
            e.width = width ? width : 4u;
            e.value = bus_norm_store_value(store_value, e.width);
            e.kind = BUS_WB_KIND_STORE;
            (void)bus_wbuf_enqueue(&e, miss_cycles, now);
        } else if (wbuf_on) {
            /* W=0 or synchronous access (MMIO path): keep FIFO ordering with
             * earlier queued transactions and wait synchronously (even when
             * miss_cycles==0, pending FIFO/BIU must still be respected). */
            (void)bus_external_sync(miss_cycles, now);
        } else if (miss_cycles) {
            bus_add_cycles(miss_cycles);
        }
        return;
    }

    /* Read miss: evict victim; write back if dirty (into write buffer when on). */
    if (bus_valid[lru_way][idx] && bus_dirty[lru_way][idx])
        bus_writeback_line(lru_way, idx);
    bus_misses++;
    bus_line_fills++;
    bus_valid[lru_way][idx] = 1;
    bus_tag[lru_way][idx] = tag;
    bus_line_pa[lru_way][idx] = phys & ~(line_bytes - 1u);
    bus_dirty[lru_way][idx] = write ? 1 : 0;
    bus_age[lru_way][idx] = bus_clock;
    if (write) bus_cacheable_writes++; else bus_cacheable_reads++;
    uint32_t fill = fb_fidelity.bus_line_fill_cycles;
    bus_fill_cycles_total += fill;
    if (wbuf_on) {
        now = bus_now();
        (void)bus_external_sync(fill, now);
    } else {
        bus_add_cycles(fill);
    }
}

void fidelity_bus_access_mva(uint32_t phys, uint32_t mva,
                             uint32_t width, int write)
{
    bus_access_impl(phys, mva, width, write, 1, 1, 0);
}

void fidelity_bus_store_mva(uint32_t phys, uint32_t mva,
                            uint32_t width, uint32_t value)
{
    /* CPU store path: records normalized store data in buffered entries. */
    bus_access_impl(phys, mva, width, 1, 1, 1, value);
}

void fidelity_bus_access_sync_mva(uint32_t phys, uint32_t mva,
                                  uint32_t width, int write)
{
    bus_access_impl(phys, mva, width, write, 1, 0, 0);
}

void fidelity_bus_access(uint32_t phys, uint32_t width, int write)
{
    /* Legacy wrapper: use the same numeric address as PA and MVA. */
    bus_access_impl(phys, phys, width, write, 1, 1, 0);
}

/* Complete bus/cache state for emulator snapshots.  Fixed-size POD layout
 * (host endianness, like the rest of Firebird's snapshot structs). */
#define BUS_PERSIST_MAGIC 0x42555331u /* "BUS1" */
#define BUS_PERSIST_VER   8u

typedef struct bus_persist {
    uint32_t magic;
    uint32_t version;
    uint32_t struct_size;
    uint32_t default_attr;
    uint32_t clock;
    uint32_t iclock;
    fidelity_config_t cfg_fidelity;
    uint64_t st_hits, st_misses, st_line_fills;
    uint64_t st_uncached_reads, st_uncached_writes;
    uint64_t st_cacheable_reads, st_cacheable_writes;
    uint64_t st_write_throughs, st_dirty_writebacks;
    uint64_t st_fill_cycles_total, st_writeback_cycles_total;
    uint64_t st_write_through_cycles_total;
    uint64_t st_uncached_read_cycles_total, st_uncached_write_cycles_total;
    uint64_t st_ihits, st_imisses, st_ifills, st_ifill_cycles_total;
    uint64_t st_wbuf_queued, st_wbuf_stores, st_wbuf_writebacks;
    uint64_t st_wbuf_completed, st_wbuf_full_stalls;
    uint64_t st_wbuf_read_conflicts, st_wbuf_drain_ops;
    uint64_t st_wbuf_wait_cycles;
    uint64_t st_burst_txns, st_burst_words, st_burst_cycles_total;
    uint64_t saved_now;
    uint64_t biu_free_at;
    uint32_t wbuf_count;
    uint32_t line_pa[BUS_MAX_WAYS][BUS_MAX_SETS];
    bus_wbuf_entry_t wbuf[FIDELITY_BUS_WBUF_MAX];
    uint8_t  phys_map[BUS_MAX_PAGES];
    uint8_t  va_map[BUS_MAX_PAGES];
    uint16_t va_sub[BUS_MAX_PAGES];
    uint32_t tag[BUS_MAX_WAYS][BUS_MAX_SETS];
    uint8_t  valid[BUS_MAX_WAYS][BUS_MAX_SETS];
    uint8_t  dirty[BUS_MAX_WAYS][BUS_MAX_SETS];
    uint32_t age[BUS_MAX_WAYS][BUS_MAX_SETS];
    uint32_t itag[BUS_IMAX_WAYS][BUS_IMAX_SETS];
    uint8_t  ivalid[BUS_IMAX_WAYS][BUS_IMAX_SETS];
    uint32_t iage[BUS_IMAX_WAYS][BUS_IMAX_SETS];
} bus_persist_t;

size_t fidelity_bus_state_size(void)
{
    return sizeof(bus_persist_t);
}

static int bus_cfg_valid(const fidelity_config_t *c);

int fidelity_bus_state_save(void *buf, size_t len)
{
    if (!buf || len < sizeof(bus_persist_t))
        return 0;
    if (!bus_cfg_valid(&fb_fidelity))
        return 0;
    uint32_t eff_depth = bus_wbuf_depth();
    /* Refuse to persist an internally inconsistent queue (config depth/model
     * changed without reset): such a blob would be rejected on load. */
    if (bus_wbuf_count && (!eff_depth || bus_wbuf_count > eff_depth))
        return 0;
    uint64_t saved_now = 0;
    uint64_t saved_biu = 0;
    uint32_t saved_count = 0;
    uint32_t drop = 0;
    if (eff_depth) {
        saved_now = bus_now();
        /* Read-only logical advance: entries already due at saved_now are
         * folded into completed stats without mutating live state. */
        while (drop < bus_wbuf_count && bus_wbuf_q[drop].due <= saved_now)
            drop++;
        uint64_t last_due = 0;
        for (uint32_t i = drop; i < bus_wbuf_count; i++) {
            uint64_t due = bus_wbuf_q[i].due;
            if (due <= saved_now || due - saved_now > BUS_WBUF_DUE_MAX)
                return 0;
            if (i > drop && due < bus_wbuf_q[i - 1].due)
                return 0;
            last_due = due;
        }
        saved_count = bus_wbuf_count - drop;
        if (saved_count == 0) {
            saved_biu = bus_biu_free_at <= saved_now ? bus_biu_free_at
                                                     : saved_now;
        } else {
            if (bus_biu_free_at != last_due ||
                bus_biu_free_at - saved_now > BUS_WBUF_DUE_MAX)
                return 0;
            saved_biu = bus_biu_free_at;
        }
    }
    bus_persist_t *p = (bus_persist_t *)calloc(1, sizeof(*p));
    if (!p)
        return 0;
    p->magic = BUS_PERSIST_MAGIC;
    p->version = BUS_PERSIST_VER;
    p->struct_size = (uint32_t)sizeof(*p);
    p->default_attr = bus_default_attr;
    p->clock = bus_clock;
    p->iclock = ibus_clock;
    p->cfg_fidelity = fb_fidelity;
    p->st_hits = bus_hits; p->st_misses = bus_misses; p->st_line_fills = bus_line_fills;
    p->st_uncached_reads = bus_uncached_reads; p->st_uncached_writes = bus_uncached_writes;
    p->st_cacheable_reads = bus_cacheable_reads; p->st_cacheable_writes = bus_cacheable_writes;
    p->st_write_throughs = bus_write_throughs; p->st_dirty_writebacks = bus_dirty_writebacks;
    p->st_fill_cycles_total = bus_fill_cycles_total;
    p->st_writeback_cycles_total = bus_writeback_cycles_total;
    p->st_write_through_cycles_total = bus_write_through_cycles_total;
    p->st_uncached_read_cycles_total = bus_uncached_read_cycles_total;
    p->st_uncached_write_cycles_total = bus_uncached_write_cycles_total;
    p->st_ihits = ibus_hits; p->st_imisses = ibus_misses;
    p->st_ifills = ibus_line_fills; p->st_ifill_cycles_total = ibus_fill_cycles_total;
    p->st_wbuf_queued = bus_wbuf_queued;
    p->st_wbuf_stores = bus_wbuf_stores;
    p->st_wbuf_writebacks = bus_wbuf_writebacks;
    p->st_wbuf_completed = bus_wbuf_completed + drop;
    p->st_wbuf_full_stalls = bus_wbuf_full_stalls;
    p->st_wbuf_read_conflicts = bus_wbuf_read_conflicts;
    p->st_wbuf_drain_ops = bus_wbuf_drain_ops;
    p->st_wbuf_wait_cycles = bus_wbuf_wait_cycles;
    p->st_burst_txns = bus_burst_txns;
    p->st_burst_words = bus_burst_words;
    p->st_burst_cycles_total = bus_burst_cycles_total;
    p->saved_now = saved_now;
    p->biu_free_at = saved_biu;
    p->wbuf_count = saved_count;
    for (uint32_t i = 0; i < p->wbuf_count; i++)
        p->wbuf[i] = bus_wbuf_q[drop + i];
    memcpy(p->line_pa, bus_line_pa, sizeof(bus_line_pa));
    memcpy(p->phys_map, bus_phys_map, sizeof(bus_phys_map));
    memcpy(p->va_map, bus_va_map, sizeof(bus_va_map));
    memcpy(p->va_sub, bus_va_sub, sizeof(bus_va_sub));
    memcpy(p->tag, bus_tag, sizeof(bus_tag));
    memcpy(p->valid, bus_valid, sizeof(bus_valid));
    memcpy(p->dirty, bus_dirty, sizeof(bus_dirty));
    memcpy(p->age, bus_age, sizeof(bus_age));
    memcpy(p->itag, ibus_tag, sizeof(ibus_tag));
    memcpy(p->ivalid, ibus_valid, sizeof(ibus_valid));
    memcpy(p->iage, ibus_age, sizeof(ibus_age));
    memcpy(buf, p, sizeof(*p));
    free(p);
    return 1;
}

static int bus_cfg_valid(const fidelity_config_t *c)
{
    if ((int)c->profile < (int)FIDELITY_PROFILE_IDEAL ||
        (int)c->profile > (int)FIDELITY_PROFILE_REAL45)
        return 0;
    if (c->bus_model > 1)
        return 0;
    if (c->bus_line_words > 64 || c->bus_icache_line_words > 64)
        return 0;
    if (c->bus_cache_sets > BUS_MAX_SETS ||
        (c->bus_cache_sets && (c->bus_cache_sets & (c->bus_cache_sets - 1))))
        return 0;
    if (c->bus_cache_ways > BUS_MAX_WAYS ||
        (c->bus_cache_ways && (c->bus_cache_ways & (c->bus_cache_ways - 1))))
        return 0;
    if (c->bus_icache_sets > BUS_IMAX_SETS ||
        (c->bus_icache_sets && (c->bus_icache_sets & (c->bus_icache_sets - 1))))
        return 0;
    if (c->bus_icache_ways > BUS_IMAX_WAYS ||
        (c->bus_icache_ways && (c->bus_icache_ways & (c->bus_icache_ways - 1))))
        return 0;
    if (c->bus_write_buffer_depth > FIDELITY_BUS_WBUF_MAX)
        return 0;
    if (c->bus_burst_min_words > 16u)
        return 0;
    if (c->bus_cache_hit_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->bus_line_fill_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->bus_line_writeback_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->bus_uncached_read_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->bus_uncached_write_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->bus_cache_hit_word_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->bus_cache_hit_half_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->bus_cache_hit_byte_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->bus_burst_setup_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->bus_burst_word_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->bus_cache_ldm_beat_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->bus_cache_write_miss_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->bus_stm_burst_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->bus_stm_line_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->bus_stm_setup_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->cpu_taken_branch_cycles > FIDELITY_MAX_CYCLE_COST ||
        c->cpu_load_use_cycles > FIDELITY_MAX_CYCLE_COST)
        return 0;
    if (c->cpu_pipeline_model > 1u)
        return 0;
    return 1;
}

int fidelity_bus_state_load(const void *buf, size_t len)
{
    if (!buf || len < sizeof(bus_persist_t))
        return 0;
    bus_persist_t *p = (bus_persist_t *)malloc(sizeof(*p));
    if (!p)
        return 0;
    memcpy(p, buf, sizeof(*p));
    if (p->magic != BUS_PERSIST_MAGIC || p->version != BUS_PERSIST_VER ||
        p->struct_size != (uint32_t)sizeof(*p) ||
        !bus_cfg_valid(&p->cfg_fidelity)) {
        free(p);
        return 0;
    }
    if (p->wbuf_count > FIDELITY_BUS_WBUF_MAX ||
        p->wbuf_count > p->cfg_fidelity.bus_write_buffer_depth ||
        (p->wbuf_count && !p->cfg_fidelity.bus_model)) {
        free(p);
        return 0;
    }
    uint32_t cfg_line_words = p->cfg_fidelity.bus_line_words;
    if (!cfg_line_words || cfg_line_words > 64)
        cfg_line_words = 8;
    uint32_t cfg_line_bytes = cfg_line_words * 4u;
    uint64_t prev_due = p->saved_now;
    for (uint32_t i = 0; i < p->wbuf_count; i++) {
        const bus_wbuf_entry_t *e = &p->wbuf[i];
        if (e->kind != BUS_WB_KIND_STORE &&
            e->kind != BUS_WB_KIND_WRITEBACK &&
            e->kind != BUS_WB_KIND_STM) {
            free(p);
            return 0;
        }
        if (e->kind == BUS_WB_KIND_STORE) {
            if (e->width != 1u && e->width != 2u && e->width != 4u) {
                free(p);
                return 0;
            }
            /* Snapshot store data is state only, but reject widths whose
             * value cannot be represented (Round16 P3). */
            if ((e->width == 1u && e->value > 0xFFu) ||
                (e->width == 2u && e->value > 0xFFFFu)) {
                free(p);
                return 0;
            }
        } else if (e->kind == BUS_WB_KIND_STM) {
            if (e->width < 4u || e->width > cfg_line_bytes ||
                (e->width & 3u)) {
                free(p);
                return 0;
            }
        } else if (e->width != cfg_line_bytes) {
            free(p);
            return 0;
        }
        /* Deadlines must be future, FIFO non-decreasing and within the
         * signed stall horizon; otherwise a malformed blob could stall the
         * CPU for UINT64_MAX cycles. */
        if (e->due <= p->saved_now ||
            e->due - p->saved_now > BUS_WBUF_DUE_MAX ||
            e->due < prev_due) {
            free(p);
            return 0;
        }
        prev_due = e->due;
    }
    if (p->wbuf_count == 0) {
        if (p->biu_free_at > p->saved_now) {
            free(p);
            return 0;
        }
    } else if (p->biu_free_at != prev_due ||
               p->biu_free_at - p->saved_now > BUS_WBUF_DUE_MAX) {
        free(p);
        return 0;
    }
    bus_default_attr = p->default_attr;
    bus_clock = p->clock;
    ibus_clock = p->iclock;
    fb_fidelity = p->cfg_fidelity;
    bus_hits = p->st_hits; bus_misses = p->st_misses; bus_line_fills = p->st_line_fills;
    bus_uncached_reads = p->st_uncached_reads; bus_uncached_writes = p->st_uncached_writes;
    bus_cacheable_reads = p->st_cacheable_reads; bus_cacheable_writes = p->st_cacheable_writes;
    bus_write_throughs = p->st_write_throughs; bus_dirty_writebacks = p->st_dirty_writebacks;
    bus_fill_cycles_total = p->st_fill_cycles_total;
    bus_writeback_cycles_total = p->st_writeback_cycles_total;
    bus_write_through_cycles_total = p->st_write_through_cycles_total;
    bus_uncached_read_cycles_total = p->st_uncached_read_cycles_total;
    bus_uncached_write_cycles_total = p->st_uncached_write_cycles_total;
    ibus_hits = p->st_ihits; ibus_misses = p->st_imisses;
    ibus_line_fills = p->st_ifills; ibus_fill_cycles_total = p->st_ifill_cycles_total;
    bus_wbuf_queued = p->st_wbuf_queued;
    bus_wbuf_stores = p->st_wbuf_stores;
    bus_wbuf_writebacks = p->st_wbuf_writebacks;
    bus_wbuf_completed = p->st_wbuf_completed;
    bus_wbuf_full_stalls = p->st_wbuf_full_stalls;
    bus_wbuf_read_conflicts = p->st_wbuf_read_conflicts;
    bus_wbuf_drain_ops = p->st_wbuf_drain_ops;
    bus_wbuf_wait_cycles = p->st_wbuf_wait_cycles;
    bus_burst_txns = p->st_burst_txns;
    bus_burst_words = p->st_burst_words;
    bus_burst_cycles_total = p->st_burst_cycles_total;
    bus_multi_remaining = 0;
    bus_multi_next_mva = 0;
    bus_multi_write = 0;
    bus_multi_cycles_left = 0;
    bus_multi_setup_cycles = 0;
    bus_multi_word_cycles = 0;
    bus_multi_started = 0;
    bus_multi_cacheable = 0;
    bus_multi_index = 0;
    bus_multi_start_phys = 0;
    bus_multi_seg_active = 0;
    bus_multi_seg_allow_wbuf = 0;
    bus_multi_seg_can_enqueue = 0;
    bus_multi_seg_line = 0;
    bus_multi_seg_words = 0;
    bus_multi_seg_pa = 0;
    bus_multi_seg_mva = 0;
    bus_multi_seg_value = 0;
    bus_multi_stm_deferred = 0;
    bus_multi_stm_count = 0;
    bus_multi_stm_done = 0;
    bus_multi_stm_settled = 0;
    /* Rebase external-bus deadlines onto the post-restore scheduler baseline
     * (emu_loop restarts local scheduler time at zero). */
    bus_clock_cycles = 0;
    memset(bus_wbuf_q, 0, sizeof(bus_wbuf_q));
    bus_wbuf_count = p->wbuf_count;
    for (uint32_t i = 0; i < p->wbuf_count; i++) {
        bus_wbuf_q[i] = p->wbuf[i];
        bus_wbuf_q[i].due = p->wbuf[i].due > p->saved_now
            ? p->wbuf[i].due - p->saved_now : 0;
    }
    bus_biu_free_at = p->biu_free_at > p->saved_now
        ? p->biu_free_at - p->saved_now : 0;
    memcpy(bus_line_pa, p->line_pa, sizeof(bus_line_pa));
    memcpy(bus_phys_map, p->phys_map, sizeof(bus_phys_map));
    memcpy(bus_va_map, p->va_map, sizeof(bus_va_map));
    memcpy(bus_va_sub, p->va_sub, sizeof(bus_va_sub));
    memcpy(bus_tag, p->tag, sizeof(bus_tag));
    memcpy(bus_valid, p->valid, sizeof(bus_valid));
    memcpy(bus_dirty, p->dirty, sizeof(bus_dirty));
    memcpy(bus_age, p->age, sizeof(bus_age));
    memcpy(ibus_tag, p->itag, sizeof(ibus_tag));
    memcpy(ibus_valid, p->ivalid, sizeof(ibus_valid));
    memcpy(ibus_age, p->iage, sizeof(ibus_age));
    free(p);
    return 1;
}

void fidelity_bus_snapshot(char *buf, size_t len)
{
    if (!buf || !len)
        return;
    uint32_t wb_depth = bus_wbuf_depth();
    uint32_t wb_pend = 0;
    uint32_t wb_done_extra = 0;
    if (wb_depth) {
        uint64_t wb_now = bus_now();
        for (uint32_t i = 0; i < bus_wbuf_count; i++) {
            if (bus_wbuf_q[i].due > wb_now)
                wb_pend++;
            else
                wb_done_extra++;
        }
    }
    snprintf(buf, len,
             "bus_model=%u line_words=%u ways=%u sets=%u hit=%u fill=%u wb=%u uncR=%u uncW=%u "
             "hits=%llu misses=%llu fills=%llu cR=%llu cW=%llu uncR_n=%llu uncW_n=%llu "
             "wet=%llu wback=%llu fill_cyc=%llu wb_cyc=%llu wt_cyc=%llu uncR_cyc=%llu uncW_cyc=%llu "
             "iline_words=%u iways=%u isets=%u i_hits=%llu i_misses=%llu i_fills=%llu i_fill_cyc=%llu "
             "wbuf_depth=%u wbuf_pend=%u wbuf_queued=%llu wbuf_stores=%llu wbuf_wbacks=%llu "
             "wbuf_done=%llu wbuf_full=%llu wbuf_conflicts=%llu wbuf_drains=%llu wbuf_wait_cyc=%llu "
             "burst_min=%u burst_setup=%u burst_word=%u burst_txns=%llu burst_words=%llu burst_cyc=%llu "
             "hit_word=%u hit_half=%u hit_byte=%u ldm_beat=%u cmiss=%u "
             "stm_burst=%u stm_line=%u stm_setup=%u "
             "pipe_model=%u pipe_branch=%u pipe_load=%u",
             fb_fidelity.bus_model, bus_line_words(), bus_ways(), bus_sets(),
             fb_fidelity.bus_cache_hit_cycles,
             fb_fidelity.bus_line_fill_cycles,
             fb_fidelity.bus_line_writeback_cycles,
             fb_fidelity.bus_uncached_read_cycles,
             fb_fidelity.bus_uncached_write_cycles,
             (unsigned long long)bus_hits,
             (unsigned long long)bus_misses,
             (unsigned long long)bus_line_fills,
             (unsigned long long)bus_cacheable_reads,
             (unsigned long long)bus_cacheable_writes,
             (unsigned long long)bus_uncached_reads,
             (unsigned long long)bus_uncached_writes,
             (unsigned long long)bus_write_throughs,
             (unsigned long long)bus_dirty_writebacks,
             (unsigned long long)bus_fill_cycles_total,
             (unsigned long long)bus_writeback_cycles_total,
             (unsigned long long)bus_write_through_cycles_total,
             (unsigned long long)bus_uncached_read_cycles_total,
             (unsigned long long)bus_uncached_write_cycles_total,
             bus_icache_line_words(), bus_icache_ways(), bus_icache_sets(),
             (unsigned long long)ibus_hits,
             (unsigned long long)ibus_misses,
             (unsigned long long)ibus_line_fills,
             (unsigned long long)ibus_fill_cycles_total,
             wb_depth, wb_pend,
             (unsigned long long)bus_wbuf_queued,
             (unsigned long long)bus_wbuf_stores,
             (unsigned long long)bus_wbuf_writebacks,
             (unsigned long long)(bus_wbuf_completed + wb_done_extra),
             (unsigned long long)bus_wbuf_full_stalls,
             (unsigned long long)bus_wbuf_read_conflicts,
             (unsigned long long)bus_wbuf_drain_ops,
             (unsigned long long)bus_wbuf_wait_cycles,
             fb_fidelity.bus_burst_min_words,
             fb_fidelity.bus_burst_setup_cycles,
             fb_fidelity.bus_burst_word_cycles,
             (unsigned long long)bus_burst_txns,
             (unsigned long long)bus_burst_words,
             (unsigned long long)bus_burst_cycles_total,
             fb_fidelity.bus_cache_hit_word_cycles,
             fb_fidelity.bus_cache_hit_half_cycles,
             fb_fidelity.bus_cache_hit_byte_cycles,
             fb_fidelity.bus_cache_ldm_beat_cycles,
             fb_fidelity.bus_cache_write_miss_cycles,
             fb_fidelity.bus_stm_burst_cycles,
             fb_fidelity.bus_stm_line_cycles,
             fb_fidelity.bus_stm_setup_cycles,
             fb_fidelity.cpu_pipeline_model,
             fb_fidelity.cpu_taken_branch_cycles,
             fb_fidelity.cpu_load_use_cycles);
    size_t n = strlen(buf);
    if (n >= len)
        return;
    const uint32_t diag_va[3] = { 0x11FB5000u, 0x11FDA800u, 0x100E0000u };
    uint8_t a_diag[3];
    for (int i = 0; i < 3; i++) {
        uint32_t va = diag_va[i];
        uint32_t page = va >> BUS_PAGE_SHIFT;
        uint32_t sub = (va >> 10) & 3u;
        uint8_t sattr = (page < BUS_MAX_PAGES)
            ? (uint8_t)((bus_va_sub[page] >> (sub * 4)) & 0xF) : 0;
        if (sattr & BUS_MAP_VALID)
            a_diag[i] = sattr;
        else if (page < BUS_MAX_PAGES && (bus_va_map[page] & BUS_MAP_VALID))
            a_diag[i] = bus_va_map[page];
        else if (page < BUS_MAX_PAGES)
            a_diag[i] = bus_phys_map[page];
        else
            a_diag[i] = 0;
    }
    uint8_t a_gray = a_diag[0], a_fb = a_diag[1], a_cached = a_diag[2];
    char tail[256];
    int t = snprintf(tail, sizeof(tail),
                     " attr_gray=%02x attr_fb=%02x attr_cached=%02x cpu_ctl=%08x",
                     a_gray, a_fb, a_cached, arm.control);
    if (t > 0 && n + (size_t)t < len)
        memcpy(buf + n, tail, (size_t)t + 1);
}
