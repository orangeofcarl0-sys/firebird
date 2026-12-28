#include <string.h>

#include "fidelity.h"
#include "bus_model.h"
#include "bus_internal.h"
#include "emu.h"

/* ---- ARM926EJ-S write buffer FIFO / BIU virtual timeline ------------- */

bus_wbuf_entry_t bus_wbuf_q[FIDELITY_BUS_WBUF_MAX];
uint32_t bus_wbuf_count;
uint64_t bus_biu_free_at;
uint64_t bus_clock_cycles;
uint64_t bus_wbuf_queued, bus_wbuf_stores, bus_wbuf_writebacks;
uint64_t bus_wbuf_completed, bus_wbuf_full_stalls;
uint64_t bus_wbuf_read_conflicts, bus_wbuf_drain_ops;
uint64_t bus_wbuf_wait_cycles;

void bus_wbuf_reset(void)
{
    memset(bus_wbuf_q, 0, sizeof(bus_wbuf_q));
    bus_wbuf_count = 0;
    bus_biu_free_at = 0;
    bus_clock_cycles = 0;
    bus_wbuf_queued = bus_wbuf_stores = bus_wbuf_writebacks = 0;
    bus_wbuf_completed = bus_wbuf_full_stalls = 0;
    bus_wbuf_read_conflicts = bus_wbuf_drain_ops = 0;
    bus_wbuf_wait_cycles = 0;
}

extern uint64_t sched_cpu_time_now(void);
#if defined(__GNUC__)
/* Standalone white-box builds link the bus model without schedule.c; the
 * emulator's schedule.c provides the strong symbol. */
__attribute__((weak)) uint64_t sched_cpu_time_now(void) { return 0; }
#endif

uint32_t bus_wbuf_depth(void)
{
    uint32_t d = fb_fidelity.bus_write_buffer_depth;
    if (!fb_fidelity.bus_model || !d || d > FIDELITY_BUS_WBUF_MAX)
        return 0;
    return d;
}

uint64_t bus_now(void)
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

uint64_t bus_wbuf_enqueue(const bus_wbuf_entry_t *e, uint32_t cycles,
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
uint32_t bus_norm_store_value(uint32_t value, uint32_t width)
{
    if (width == 1u)
        return value & 0xFFu;
    if (width == 2u)
        return value & 0xFFFFu;
    return value;
}

uint64_t bus_wbuf_conflict(uint32_t pa, uint32_t width, uint64_t now)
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
uint64_t bus_external_sync(uint32_t cycles, uint64_t now)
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

void bus_add_cycles(uint64_t cycles)
{
    if (!cycles)
        return;
    if (cycles > 0x7fffffffULL)
        cycles = 0x7fffffffULL;
    cycle_count_delta += (int)cycles;
    bus_clock_cycles += cycles;
}

uint32_t bus_clamp_cycles(uint64_t cycles)
{
    return cycles > 0x7fffffffULL ? 0x7fffffffu : (uint32_t)cycles;
}

