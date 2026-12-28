#include <string.h>

#include "bus_model.h"
#include "bus_internal.h"

/* ---- MMU-derived physical/virtual attribute map and RAM ranges ------- */

uint8_t bus_phys_map[BUS_MAX_PAGES];
uint8_t bus_va_map[BUS_MAX_PAGES];
/* Per-4KiB-page 4 nibbles of attributes for 1KiB fine/tiny VA subpages. */
uint16_t bus_va_sub[BUS_MAX_PAGES];
uint8_t bus_default_attr = BUS_MAP_VALID;

/* Platform RAM/ROM ranges (set by mem.c).  Empty = unconfigured (legacy). */
uint32_t bus_ram_base[BUS_MAX_RAM_RANGES];
uint32_t bus_ram_size[BUS_MAX_RAM_RANGES];
uint32_t bus_ram_range_count;

void bus_attr_reset(void)
{
    memset(bus_phys_map, 0, sizeof(bus_phys_map));
    memset(bus_va_map, 0, sizeof(bus_va_map));
    memset(bus_va_sub, 0, sizeof(bus_va_sub));
    bus_default_attr = BUS_MAP_VALID;
}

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

int bus_addr_in_ram(uint32_t addr, uint32_t size)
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

uint8_t bus_lookup_attr(uint32_t phys, uint32_t mva, int use_va)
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

