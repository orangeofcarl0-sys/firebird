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
    bus_dirty_writebacks++;
    bus_writeback_cycles_total += cycles;
    bus_add_cycles(cycles);
    bus_dirty[w][idx] = 0;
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
    bus_add_cycles(fill);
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

static void bus_access_impl(uint32_t phys, uint32_t mva,
                            uint32_t width, int write, int use_va)
{
    if (!fb_fidelity.bus_model)
        return;
    (void)width; /* single 32-bit AHB transaction; LDM/STM arrive per word */
    uint8_t attr = bus_lookup_attr(phys, mva, use_va);
    int cacheable = (attr & BUS_MAP_CACHE) != 0;
    int bufferable = (attr & BUS_MAP_BUF) != 0;
    /* ARM926EJ-S: no translation when MMU off; D-cache only operates when
     * both MMU (control.M) and D-cache enable (control.C) are set. */
    if (!(arm.control & 1) || !(arm.control & 4)) {
        cacheable = 0;
        bufferable = 0;
    }

    if (!cacheable) {
        uint32_t cycles = write ? fb_fidelity.bus_uncached_write_cycles
                                : fb_fidelity.bus_uncached_read_cycles;
        if (write) {
            bus_uncached_writes++;
            bus_uncached_write_cycles_total += cycles;
        } else {
            bus_uncached_reads++;
            bus_uncached_read_cycles_total += cycles;
        }
        bus_add_cycles(cycles);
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
     * write-back.  Unbuffered write-through stores hit the external bus
     * every time; write-back updates the line and defers writeback to
     * eviction/clean. */
    if (write && !bufferable) {
        bus_cacheable_writes++;
        bus_write_throughs++;
        uint32_t cycles = fb_fidelity.bus_uncached_write_cycles;
        bus_write_through_cycles_total += cycles;
        bus_add_cycles(cycles);
        for (way = 0; way < ways; way++) {
            if (bus_valid[way][idx] && bus_tag[way][idx] == tag) {
                bus_hits++;
                bus_age[way][idx] = bus_clock;
                if (fb_fidelity.bus_cache_hit_cycles)
                    bus_add_cycles(fb_fidelity.bus_cache_hit_cycles);
                return;
            }
        }
        bus_misses++; /* write-through no-write-allocate */
        return;
    }

    for (way = 0; way < ways; way++) {
        if (bus_valid[way][idx] && bus_tag[way][idx] == tag) {
            bus_hits++;
            bus_age[way][idx] = bus_clock;
            if (write) {
                bus_dirty[way][idx] = 1;
                bus_cacheable_writes++;
            } else {
                bus_cacheable_reads++;
            }
            bus_add_cycles(fb_fidelity.bus_cache_hit_cycles);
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

    /* Miss: evict victim; write back if dirty. */
    if (bus_valid[lru_way][idx] && bus_dirty[lru_way][idx])
        bus_writeback_line(lru_way, idx);
    bus_misses++;
    bus_line_fills++;
    bus_valid[lru_way][idx] = 1;
    bus_tag[lru_way][idx] = tag;
    bus_dirty[lru_way][idx] = write ? 1 : 0;
    bus_age[lru_way][idx] = bus_clock;
    if (write) bus_cacheable_writes++; else bus_cacheable_reads++;
    uint32_t fill = fb_fidelity.bus_line_fill_cycles;
    bus_fill_cycles_total += fill;
    bus_add_cycles(fill);
}

void fidelity_bus_access_mva(uint32_t phys, uint32_t mva,
                             uint32_t width, int write)
{
    bus_access_impl(phys, mva, width, write, 1);
}

void fidelity_bus_access(uint32_t phys, uint32_t width, int write)
{
    /* Legacy wrapper: use the same numeric address as PA and MVA. */
    bus_access_impl(phys, phys, width, write, 1);
}

/* Complete bus/cache state for emulator snapshots.  Fixed-size POD layout
 * (host endianness, like the rest of Firebird's snapshot structs). */
#define BUS_PERSIST_MAGIC 0x42555331u /* "BUS1" */
#define BUS_PERSIST_VER   2u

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

int fidelity_bus_state_save(void *buf, size_t len)
{
    if (!buf || len < sizeof(bus_persist_t))
        return 0;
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
    snprintf(buf, len,
             "bus_model=%u line_words=%u ways=%u sets=%u hit=%u fill=%u wb=%u uncR=%u uncW=%u "
             "hits=%llu misses=%llu fills=%llu cR=%llu cW=%llu uncR_n=%llu uncW_n=%llu "
             "wet=%llu wback=%llu fill_cyc=%llu wb_cyc=%llu wt_cyc=%llu uncR_cyc=%llu uncW_cyc=%llu "
             "iline_words=%u iways=%u isets=%u i_hits=%llu i_misses=%llu i_fills=%llu i_fill_cyc=%llu",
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
             (unsigned long long)ibus_fill_cycles_total);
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
    char tail[160];
    int t = snprintf(tail, sizeof(tail),
                     " attr_gray=%02x attr_fb=%02x attr_cached=%02x cpu_ctl=%08x",
                     a_gray, a_fb, a_cached, arm.control);
    if (t > 0 && n + (size_t)t < len)
        memcpy(buf + n, tail, (size_t)t + 1);
}
