#ifndef BUS_MODEL_H
#define BUS_MODEL_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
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
void fidelity_bus_mmu_set_default(int cacheable, int bufferable);
void fidelity_bus_cache_invalidate(void);
void fidelity_bus_cache_clean(void);
void fidelity_bus_cache_invalidate_line(uint32_t mva);
void fidelity_bus_cache_clean_line(uint32_t mva);
void fidelity_bus_cache_clean_invalidate_line(uint32_t mva);
uint32_t fidelity_bus_cache_test_clean(int invalidate);
/* ARM926EJ-S instruction cache (VIVT, 16 KiB 4-way 8-word / 128 sets).
 * Timing/tag model only: instruction bytes stay coherent in backing memory. */
void fidelity_bus_icache_invalidate(void);
void fidelity_bus_icache_invalidate_line(uint32_t mva);
int fidelity_bus_icache_access(uint32_t mva);
int fidelity_bus_icache_access_range(uint32_t mva_start, uint32_t mva_end);
void fidelity_bus_access(uint32_t phys, uint32_t width, int write);
void fidelity_bus_access_mva(uint32_t phys, uint32_t mva,
                             uint32_t width, int write);
void fidelity_bus_snapshot(char *buf, size_t len);

/* Full bus/cache state serialization for emulator snapshots (save/restore). */
size_t fidelity_bus_state_size(void);
int fidelity_bus_state_save(void *buf, size_t len);
int fidelity_bus_state_load(const void *buf, size_t len);

#ifdef __cplusplus
}
#endif

#endif
