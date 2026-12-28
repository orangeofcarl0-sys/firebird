#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "emu.h"
#include "schedule.h"
#include "bus_model.h"

sched_state sched;
uint32_t sched_event_cputick;
/* Full CPU-rate windows crossed by the scheduler loop.  The local scheduler
 * tick is sched.next_cputick + cycle_count_delta (within the current window);
 * epoch + local is a monotonic virtual CPU cycle timeline.  Reset with the
 * scheduler and rebased to zero when a snapshot is resumed (bus state load
 * rebases pending transaction deadlines to the same zero baseline). */
static uint64_t sched_epoch_cycles;

uint64_t sched_cpu_time_now(void) {
    int64_t local = (int64_t)sched.next_cputick + (int64_t)cycle_count_delta;
    int64_t t = (int64_t)sched_epoch_cycles + local;
    return t > 0 ? (uint64_t)t : 0;
}

static inline uint32_t muldiv(uint32_t a, uint32_t b, uint32_t c) {
#if defined(__i386__) || defined(__x86_64__)
    __asm__ ("mull %1; divl %2" : "+a" (a) : "m" (b), "m" (c) : "edx");
    return a;
#else
    uint64_t d = a;
    d *= b;
    return d / c;
#endif
}

void sched_reset(void) {
    const uint32_t def_rates[] = { 0, 0, 0, 27000000, 12000000, 32768 };
    memcpy(sched.clock_rates, def_rates, sizeof(def_rates));
    memset(sched.items, 0, sizeof sched.items);
    sched_epoch_cycles = 0;
}

void event_repeat(int index, uint32_t ticks) {
    struct sched_item *item = &sched.items[index];

    uint32_t prev = item->tick;
    item->second = ticks / sched.clock_rates[item->clock];
    item->tick = ticks % sched.clock_rates[item->clock];
    if (prev >= sched.clock_rates[item->clock] - item->tick) {
        item->second++;
        item->tick -= sched.clock_rates[item->clock];
    }
    item->tick += prev;

    item->cputick = muldiv(item->tick, sched.clock_rates[CLOCK_CPU], sched.clock_rates[item->clock]);
}

void sched_update_next_event(uint32_t cputick) {
    sched.next_cputick = sched.clock_rates[CLOCK_CPU];
    sched.next_index = -1;
    for (int i = 0; i < SCHED_NUM_ITEMS; i++) {
        struct sched_item *item = &sched.items[i];
        if (item->proc != NULL && item->second == 0 && item->cputick < sched.next_cputick) {
            sched.next_cputick = item->cputick;
            sched.next_index = i;
        }
    }
    //printf("Next event: (%8d,%d)\n", next_cputick, next_index);
    cycle_count_delta = cputick - sched.next_cputick;
}

uint32_t sched_process_pending_events() {
    uint32_t cputick = sched.next_cputick + cycle_count_delta;
    /* Reap write-buffer transactions whose external bus time elapsed before
     * device/timer callbacks observe state. */
    fidelity_bus_scheduler_sync();
    while (cputick >= sched.next_cputick) {
        if (sched.next_index < 0) {
            //printf("[%8d] New second\n", cputick);
            int i;
            for (i = 0; i < SCHED_NUM_ITEMS; i++) {
                if (sched.items[i].second >= 0)
                    sched.items[i].second--;
            }
            cputick -= sched.clock_rates[CLOCK_CPU];
            sched_epoch_cycles += sched.clock_rates[CLOCK_CPU];
        } else {
            //printf("[%8d/%8d] Event %d\n", cputick, next_cputick, next_index);
            sched.items[sched.next_index].second = -1;
            uint32_t rate = sched.clock_rates[CLOCK_CPU];
            sched_event_cputick = rate ? (cputick % rate) : cputick;
            fidelity_bus_scheduler_sync();
            sched.items[sched.next_index].proc(sched.next_index);
        }
        sched_update_next_event(cputick);
    }
    return cputick;
}

void event_clear(int index) {
    uint32_t cputick = sched_process_pending_events();

    sched.items[index].second = -1;

    sched_update_next_event(cputick);
}
void event_set(int index, int ticks) {
    uint32_t cputick = sched_process_pending_events();

    struct sched_item *item = &sched.items[index];
    item->tick = muldiv(cputick, sched.clock_rates[item->clock], sched.clock_rates[CLOCK_CPU]);
    event_repeat(index, ticks);

    sched_update_next_event(cputick);
}

uint32_t event_ticks_remaining(int index) {
    uint32_t cputick = sched_process_pending_events();

    struct sched_item *item = &sched.items[index];
    return item->second * sched.clock_rates[item->clock]
            + item->tick - muldiv(cputick, sched.clock_rates[item->clock], sched.clock_rates[CLOCK_CPU]);
}

void sched_set_clocks(int count, uint32_t *new_rates) {
    if (!new_rates || count <= 0 || !new_rates[CLOCK_CPU])
        return; /* reject invalid zero CPU rate rather than divide by zero */
    uint32_t cputick = sched_process_pending_events();

    uint32_t remaining[SCHED_NUM_ITEMS];
    int i;
    for (i = 0; i < SCHED_NUM_ITEMS; i++) {
        struct sched_item *item = &sched.items[i];
        if (item->second >= 0)
            remaining[i] = event_ticks_remaining(i);
    }
    uint32_t old_cpu = sched.clock_rates[CLOCK_CPU];
    uint32_t new_cpu = new_rates[CLOCK_CPU];
    cputick = (old_cpu && new_cpu) ? muldiv(cputick, new_cpu, old_cpu) : 0;
    if (old_cpu && new_cpu) {
        uint64_t whole = sched_epoch_cycles / old_cpu;
        uint64_t rem = sched_epoch_cycles % old_cpu;
        sched_epoch_cycles = whole * new_cpu +
            (rem * (uint64_t)new_cpu + old_cpu / 2u) / old_cpu;
    } else {
        sched_epoch_cycles = 0;
    }
    /* Convert pending bus/write-buffer deadlines to the new CPU cycle unit
     * before applying the new clock rates. */
    fidelity_bus_time_rescale(old_cpu, new_cpu);
    memcpy(sched.clock_rates, new_rates, sizeof(uint32_t) * count);
    for (i = 0; i < SCHED_NUM_ITEMS; i++) {
        struct sched_item *item = &sched.items[i];
        if (item->second >= 0) {
            item->tick = muldiv(cputick, sched.clock_rates[item->clock], sched.clock_rates[CLOCK_CPU]);
            event_repeat(i, remaining[i]);
        }
    }

    sched_update_next_event(cputick);
}

bool sched_resume(const emu_snapshot *snapshot)
{
    struct sched_state new_sched;
    if(!snapshot_read(snapshot, &new_sched, sizeof(new_sched)))
        return false;

    // sched_item::proc is a function pointer.
    // Obviously, it's not possible to just save and restore that one,
    // so we use the already initialized sched_state as source
    // for the proper proc values.
    for(int i = 0; i < SCHED_NUM_ITEMS; ++i)
    {
        if(new_sched.items[i].proc && !sched.items[i].proc)
            return false; // proc was set, but we don't have it

        new_sched.items[i].proc = sched.items[i].proc;
    }

    sched = new_sched;
    /* emu_loop() restarts the local scheduler phase at 0 after resume and
     * bus_state_load() rebased pending deadlines to that same baseline. */
    sched_epoch_cycles = 0;

    return true;
}

bool sched_suspend(emu_snapshot *snapshot)
{
    return snapshot_write(snapshot, &sched, sizeof(sched));
}
