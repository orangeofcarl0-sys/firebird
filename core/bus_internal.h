#ifndef BUS_INTERNAL_H
#define BUS_INTERNAL_H

#include <stddef.h>
#include <stdint.h>

#include "fidelity.h"
#include "bus_model.h"

/* Shared internals of the ARM926EJ-S bus/cache/write-buffer timing model.
 *
 * Layering (see docs/analysis/FIREBIRD_HW_MODEL_ARCHITECTURE_2026-12-29.md):
 *   bus_attr.c   - MMU-derived attribute map + platform RAM/ROM ranges
 *   bus_wbuf.c   - virtual time helpers + write-buffer FIFO/BIU timeline
 *   bus_burst.c  - LDM/STM burst contexts, STM line-segment/deferred writes
 *   bus_model.c  - D/I-cache state, access orchestration, persistence/snapshot
 *
 * The public API remains bus_model.h; this header is only for the bus model
 * translation units and the standalone white-box test build. */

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
#define BUS_MAX_RAM_RANGES 8u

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
    uint32_t width;    /* bytes: 1/2/4 for stores, segment/line bytes */
    uint32_t value;    /* store data (state only; memory stays coherent) */
    uint8_t  kind;
    uint8_t  pad[3];
    uint64_t due;      /* absolute virtual CPU cycle completion deadline */
} bus_wbuf_entry_t;

/* ---- bus_attr.c state and internal interface ------------------------- */
extern uint8_t bus_phys_map[BUS_MAX_PAGES];
extern uint8_t bus_va_map[BUS_MAX_PAGES];
/* Per-4KiB-page 4 nibbles of attributes for 1KiB fine/tiny VA subpages. */
extern uint16_t bus_va_sub[BUS_MAX_PAGES];
extern uint8_t bus_default_attr;
extern uint32_t bus_ram_base[BUS_MAX_RAM_RANGES];
extern uint32_t bus_ram_size[BUS_MAX_RAM_RANGES];
extern uint32_t bus_ram_range_count;

void bus_attr_reset(void);
int bus_addr_in_ram(uint32_t addr, uint32_t size);
uint8_t bus_lookup_attr(uint32_t phys, uint32_t mva, int use_va);

/* ---- bus_wbuf.c state and internal interface ------------------------- */
extern bus_wbuf_entry_t bus_wbuf_q[FIDELITY_BUS_WBUF_MAX];
extern uint32_t bus_wbuf_count;
extern uint64_t bus_biu_free_at;
extern uint64_t bus_clock_cycles;
extern uint64_t bus_wbuf_queued, bus_wbuf_stores, bus_wbuf_writebacks;
extern uint64_t bus_wbuf_completed, bus_wbuf_full_stalls;
extern uint64_t bus_wbuf_read_conflicts, bus_wbuf_drain_ops;
extern uint64_t bus_wbuf_wait_cycles;

void bus_wbuf_reset(void);
uint32_t bus_wbuf_depth(void);
uint64_t bus_now(void);
void bus_add_cycles(uint64_t cycles);
uint32_t bus_clamp_cycles(uint64_t cycles);
uint64_t bus_wbuf_enqueue(const bus_wbuf_entry_t *e, uint32_t cycles,
                          uint64_t now);
uint64_t bus_wbuf_conflict(uint32_t pa, uint32_t width, uint64_t now);
uint64_t bus_external_sync(uint32_t cycles, uint64_t now);
uint32_t bus_norm_store_value(uint32_t value, uint32_t width);

/* ---- bus_burst.c state and internal interface ------------------------ */
extern uint64_t bus_burst_txns, bus_burst_words, bus_burst_cycles_total;
extern uint32_t bus_multi_remaining;
extern uint32_t bus_multi_next_mva;
extern int bus_multi_write;
extern uint64_t bus_multi_cycles_left;
extern uint32_t bus_multi_setup_cycles;
extern uint32_t bus_multi_word_cycles;
extern int bus_multi_started;
/* Cacheable LDM/STM context: per-register sequential cache transfers after
 * the first; WB STM write beats are charged unconditionally by access path. */
extern int bus_multi_cacheable;
extern uint32_t bus_multi_index;
extern uint32_t bus_multi_start_phys;
/* Cacheable WB STM cold line-segment accumulator. */
extern int bus_multi_seg_active;
extern int bus_multi_seg_allow_wbuf;
extern int bus_multi_seg_can_enqueue;
extern uint32_t bus_multi_seg_line;
extern uint32_t bus_multi_seg_words;
extern uint32_t bus_multi_seg_pa;
extern uint32_t bus_multi_seg_mva;
extern uint32_t bus_multi_seg_value;
/* Non-cacheable STM write burst deferred settlement. */
extern int bus_multi_stm_deferred;
extern uint32_t bus_multi_stm_done;
extern int bus_multi_stm_settled;

void bus_burst_reset(void);
void bus_burst_reset_context(void);
uint64_t bus_stm_service_cycles(uint32_t words);
void bus_stm_deferred_settle(void);
void bus_stm_cache_word(int hit, uint32_t phys, uint32_t mva, uint32_t value,
                        int allow_wbuf, int can_enqueue, int last,
                        uint32_t line_bytes);
/* Accounting hook from burst layer into model-owned cache statistics. */
void bus_model_note_uncached_write_cycles(uint64_t cycles);

#endif /* BUS_INTERNAL_H */
