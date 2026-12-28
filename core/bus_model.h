#ifndef BUS_MODEL_H
#define BUS_MODEL_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* JIT-emitted calls use the SysV x86_64 argument registers even when the
 * host binary is built for Windows x64; mirror cpu.h's SYSVABI attribute. */
#if defined(__x86_64__) && (defined(_WIN32) || defined(WIN32))
#define FIDELITY_SYSVABI __attribute__((sysv_abi))
#else
#define FIDELITY_SYSVABI
#endif

/* Simulation-level memory/cache/bus timing model for Classic ARM926EJ-S.
 * It is intentionally state/timing-only: actual guest memory contents stay
 * coherent in the backing arrays, while cache tags/line fills and uncached
 * bus transactions consume virtual CPU cycles.
 *
 * Physical memory attributes come from the guest ARM MMU descriptors
 * (C/B bits), not from hardcoded address ranges. */

void fidelity_bus_reset(void);
void fidelity_bus_mmu_clear(void);
void fidelity_bus_mmu_map(uint32_t phys, uint32_t size,
                          int cacheable, int bufferable);
void fidelity_bus_mmu_map_va(uint32_t va, uint32_t size,
                             int cacheable, int bufferable);
void fidelity_bus_mmu_map_va_1k(uint32_t va, int cacheable, int bufferable);
/* Physical RAM/ROM regions eligible for LDM/STM burst coalescing and
 * cacheable multi-register beats.  MMIO windows outside these ranges keep
 * per-word device timing.  With no ranges registered (standalone tests or
 * before memory init), all mapped pages are treated as RAM. */
void fidelity_bus_clear_ram_ranges(void);
void fidelity_bus_add_ram_range(uint32_t base, uint32_t size);
void fidelity_bus_mmu_set_default(int cacheable, int bufferable);
void fidelity_bus_cache_invalidate(void);
void fidelity_bus_cache_clean(void);
void fidelity_bus_cache_invalidate_line(uint32_t mva);
void fidelity_bus_cache_clean_line(uint32_t mva);
void fidelity_bus_cache_clean_invalidate_line(uint32_t mva);
uint32_t fidelity_bus_cache_test_clean(int invalidate);
/* Multi-register LDM/STM burst context.  Call begin() before the first
 * register transfer and end() after the last; count_and_write packs
 * count (low 31 bits, 1..16) and write flag (bit 31).  Non-cacheable LDM
 * reads and uncached STM writes with uniform attributes in one 4 KiB page
 * use burst context; bufferable STM with an active write buffer keeps
 * per-word entries.  Uncached STM writes use the bus_stm_* decomposition
 * (line8/4-word burst + scalar miss slots + setup) settled for completed
 * words at end/abort; cacheable WB STM misses split into 32 B line segment
 * burst transactions (BUS_WB_KIND_STM) settled at the line transition or
 * instruction end/abort.  abort()/end() flush/settle completed words only. */
void FIDELITY_SYSVABI fidelity_bus_burst_begin(uint32_t mva,
                                                uint32_t count_and_write);
void FIDELITY_SYSVABI fidelity_bus_burst_end(void);
void FIDELITY_SYSVABI fidelity_bus_burst_abort(void);
/* ARM926EJ-S instruction cache (VIVT, 16 KiB 4-way 8-word / 128 sets).
 * Timing/tag model only: instruction bytes stay coherent in backing memory. */
void fidelity_bus_icache_invalidate(void);
void fidelity_bus_icache_invalidate_line(uint32_t mva);
int fidelity_bus_icache_access(uint32_t mva);
int fidelity_bus_icache_access_range(uint32_t mva_start, uint32_t mva_end);
void fidelity_bus_access(uint32_t phys, uint32_t width, int write);
void fidelity_bus_access_mva(uint32_t phys, uint32_t mva,
                             uint32_t width, int write);
/* CPU store path (normalized value captured in buffered write entries). */
void fidelity_bus_store_mva(uint32_t phys, uint32_t mva,
                            uint32_t width, uint32_t value);
/* Physical/MMIO transaction that must never be accepted into the write
 * buffer (device register side effects stay synchronous with the CPU). */
void fidelity_bus_access_sync_mva(uint32_t phys, uint32_t mva,
                                  uint32_t width, int write);

/* ARM926EJ-S write buffer / BIU timing-state model.
 * FIFO of buffered write transactions (uncached C=0,B=1 stores, scalar
 * cacheable WB no-write-allocate write misses, cacheable WB STM line-segment
 * burst entries (kind 3, width=4*L, value=first word), and dirty write-back
 * evictions) drained against the monotonic virtual CPU cycle timeline from
 * schedule.c.  Timing/state only: backing guest memory stays coherent (no
 * deferred DMA visibility yet).  Default depth 4 from real membench46 v4;
 * depth 0 keeps legacy synchronous timing.  `_drain` models MCR c7,c10,4. */
void fidelity_bus_write_buffer_drain(void);
uint32_t fidelity_bus_write_buffer_pending(void);
void fidelity_bus_scheduler_sync(void);
void fidelity_bus_time_rescale(uint32_t old_rate, uint32_t new_rate);
void fidelity_bus_snapshot(char *buf, size_t len);

/* Full bus/cache state serialization for emulator snapshots (save/restore). */
size_t fidelity_bus_state_size(void);
int fidelity_bus_state_save(void *buf, size_t len);
int fidelity_bus_state_load(const void *buf, size_t len);

#ifdef __cplusplus
}
#endif

#endif
