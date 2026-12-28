#include <string.h>

#include "fidelity.h"
#include "bus_model.h"
#include "bus_internal.h"
#include "emu.h"
#include "cpu.h"

/* ---- Multi-register LDM/STM external burst + cacheable STM writes ---- */

uint64_t bus_burst_txns, bus_burst_words, bus_burst_cycles_total;
uint32_t bus_multi_remaining;
uint32_t bus_multi_next_mva;
int bus_multi_write;
uint64_t bus_multi_cycles_left;
uint32_t bus_multi_setup_cycles;
uint32_t bus_multi_word_cycles;
int bus_multi_started;
int bus_multi_cacheable;
uint32_t bus_multi_index;
uint32_t bus_multi_start_phys;
int bus_multi_seg_active;
int bus_multi_seg_allow_wbuf;
int bus_multi_seg_can_enqueue;
uint32_t bus_multi_seg_line;
uint32_t bus_multi_seg_words;
uint32_t bus_multi_seg_pa;
uint32_t bus_multi_seg_mva;
uint32_t bus_multi_seg_value;
int bus_multi_stm_deferred;
uint32_t bus_multi_stm_done;
int bus_multi_stm_settled;

/* STM write burst decomposition (membench47 v1): an 8-word line/full batch
 * costs bus_stm_line_cycles; otherwise one 4-word burst (if >=4 words)
 * costs bus_stm_burst_cycles and remaining words are scalar miss slots
 * (bus_cache_write_miss_cycles each).  Cacheable WB misses apply this per
 * 32 B line segment; uncached STM writes apply it to the register list and
 * add bus_stm_setup_cycles once per instruction. */
uint64_t bus_stm_service_cycles(uint32_t words)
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
void bus_stm_deferred_settle(void)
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
    bus_model_note_uncached_write_cycles(cost);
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

void bus_stm_cache_word(int hit, uint32_t phys, uint32_t mva,
                        uint32_t value, int allow_wbuf,
                        int can_enqueue, int last, uint32_t line_bytes)
{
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


void bus_burst_reset_context(void)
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
    bus_stm_seg_clear();
    bus_multi_stm_deferred = 0;
    bus_multi_stm_done = 0;
    bus_multi_stm_settled = 0;
}

void bus_burst_reset(void)
{
    bus_burst_txns = bus_burst_words = bus_burst_cycles_total = 0;
    bus_burst_reset_context();
}
