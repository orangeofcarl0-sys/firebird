#ifndef FIDELITY_H
#define FIDELITY_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Hardware-fidelity profiles for the firebird-hw fork.
 *
 * FIDELITY_IDEAL is the default and preserves upstream firebird behaviour.
 * FIDELITY_REAL31 is calibrated against real TI-Nspire CAS Classic hardware
 * running official OS 3.10.392 / boot2 3.1.131 (measurements recorded in
 * refs/os_re/analysis/REAL_HW_BASELINE_31_2026-12-24.md).
 *
 * Model wiring is intentionally layered: this module owns profile values,
 * env overrides and event tracing; subsystem models (USB, NAND, LCD, PMU)
 * read fb_fidelity and call fidelity_trace() once wired.
 */
typedef enum {
    FIDELITY_PROFILE_IDEAL = 0,
    FIDELITY_PROFILE_REAL31 = 1,
    FIDELITY_PROFILE_REAL45 = 2,
} fidelity_profile_t;

typedef struct fidelity_config {
    fidelity_profile_t profile;

    /* USB controller / host-visible timing (microseconds). */
    uint32_t usb_prime_delay_us;
    uint32_t usb_complete_delay_us;
    uint32_t usb_echo_rtt_us;       /* real31 baseline p50: 3300 us */
    uint32_t usb_chunk_rtt_us;      /* real31 PUT 252B chunk p50: 2400 us */
    uint32_t usb_urb_timeout_ms;    /* bulk OUT wait-for-prime timeout model */
    uint32_t usb_out_backpressure;  /* hold bulk OUT until endpoint primed */
    uint32_t usb_prime_drop_after;  /* fault injection: drop EP1 prime after N */
    uint32_t usbip_poll_us;         /* USB/IP host poll interval (0=10ms legacy) */
    uint32_t usb_td_error_after;    /* fault: complete EP1 OUT TD with error after N */
    uint32_t usb_td_error_flags;    /* dTD status bits for injected error */

    /* NAND / FlashFX timing (microseconds). */
    uint32_t nand_read_delay_us;    /* per RAW NAND READ0 command */
    uint32_t nand_page_program_us;  /* per PAGEPROG operation */
    uint32_t nand_block_erase_us;   /* per block ERASE operation */
    uint32_t nand_gc_pause_us;
    uint32_t nand_low_free_bytes;

    /* Display / memory subsystem timing. */
    uint32_t lcd_scanline_us;
    uint32_t uncached_lo;          /* physical range [lo, hi) read penalty */
    uint32_t uncached_hi;
    uint32_t uncached_access_ns;   /* penalty per read in the range */
    /* Opt-in PL110 DMA / SDRAM contention + FIFO underrun state model.
     * Frame-level FIFO occupancy derived from LCD timing regs, CPU read
     * burst virtual time, and PL110 FIFO depth. Defaults off; enable with
     * FB_FIDELITY_LCD_DMA=1. */
    uint32_t lcd_dma_model;
    uint32_t lcd_dma_lo;           /* CPU framebuffer reads competing with DMA */
    uint32_t lcd_dma_hi;
    uint32_t lcd_dma_fifo_words;   /* modeled PL110 FIFO depth (words) */
    uint32_t lcd_dma_burst_gap_ns; /* max read gap still treated as one CPU burst */

    /* Power / APD. */
    uint32_t apd_timeout_ms;

    /* Realtime pacing granularity for headless realtime mode (0=disabled). */
    uint32_t pace_us;

    /* Simulation-level memory/cache/bus timing model (off=legacy). */
    uint32_t bus_model;
    uint32_t bus_line_words;          /* default 8 (32 B ARM926 line) */
    uint32_t bus_cache_sets;          /* default 64 */
    uint32_t bus_cache_ways;          /* default 4 */
    uint32_t bus_cache_hit_cycles;    /* extra cycles on cache hit */
    uint32_t bus_line_fill_cycles;    /* cycles per cache line fill */
    uint32_t bus_line_writeback_cycles; /* cycles per dirty line writeback */
    uint32_t bus_uncached_read_cycles;
    uint32_t bus_uncached_write_cycles;
    uint32_t bus_icache_line_words;  /* default 8 (32 B ARM926 I-cache line) */
    uint32_t bus_icache_sets;        /* default 128 (16 KiB / 4-way / 32 B) */
    uint32_t bus_icache_ways;        /* default 4 */
    /* ARM926 write buffer FIFO depth (entries; 0=off/legacy synchronous).
     * Default 4 fitted from real membench46 v4 cold write-miss store bursts
     * (4-entry FIFO, ~6.22 cycles/store); configurable, max 32. */
    uint32_t bus_write_buffer_depth;
    /* Multi-register LDM/STM external burst timing for non-cacheable memory.
     * Real-device membench45 v2/v3 on Classic OS4.54.48 (120 MHz CPU)
     * measured uncached LDM2/4/8 blocks; after adding the ARM926 pipeline
     * model (taken branch +2, load-use interlock +1, cached LDM beat +1 per
     * register after the first), LDM4/8 fit setup 15 + word 2 with
     * min_words=4; LDM2 stays on scalar timing. */
    uint32_t bus_burst_min_words;      /* default 4 */
    uint32_t bus_burst_setup_cycles;   /* default 15 */
    uint32_t bus_burst_word_cycles;    /* default 2 */
    /* Cacheable load-hit service cost by access width (cycles added on top
     * of bus_cache_hit_cycles).  With the Round10 ARM926 pipeline model the
     * scalar word load-use latency is modeled by cpu_load_use_cycles, while
     * byte/half loads show ~+1 cycle per load in real membench45 v2/v3
     * (word 3.64, half 4.57, byte 4.54 cycles/load); defaults 0/1/1.
     * Cached scalar store hits use only bus_cache_hit_cycles; warm
     * multi-register STM hits additionally charge the beat field below. */
    uint32_t bus_cache_hit_word_cycles;  /* default 0 */
    uint32_t bus_cache_hit_half_cycles;  /* default 1 */
    uint32_t bus_cache_hit_byte_cycles;  /* default 1 */
    /* Extra CPU cycles per register after the first for multi-register
     * cached transfers: cacheable LDM reads and cacheable STM write hits
     * (ARM926 sequential cache beats; real membench46 shows warm scalar
     * store hits base-only while warm STM2/4/8 add count-1 beats).  min_words=0
     * disables all multi-register modeling; cacheable LDM requires
     * count >= bus_burst_min_words, cacheable STM requires count >= 2.
     * LDM beat is charged for every matched word after the first (including
     * a new-line miss word which also pays linefill); cacheable WB STM beat
     * is charged for every matched word after the first on both cache hits
     * and no-write-allocate write misses (membench47 warmline mixed data);
     * the write-through STM path preserves per-word timing without it. */
    uint32_t bus_cache_ldm_beat_cycles;  /* default 1 */
    /* Scalar single-word slot for a cacheable write-back write miss
     * (no-write-allocate): the store is sent to the write buffer / external
     * write path instead of allocating a cache line.  Real membench46 v4
     * cold scalar burst data (8..2048 stores) fits a 4-entry write buffer
     * with ~6.22 cycles/store service (default 6, ~0.22 residual); also the
     * base single-word slot of the STM burst decomposition below. */
    uint32_t bus_cache_write_miss_cycles; /* default 6 */
    /* STM write burst decomposition (real membench47 v1, Classic OS4.54.48):
     * an STM line segment / uncached STM is transferred as an 8-word
     * full-line burst when aligned full 8 words, otherwise one 4-word burst
     * when it has >=4 words plus scalar misses for the rest, or all scalar
     * misses when <4 words.  Defaults: 4-word burst 12 cycles (2 scalar
     * slots; observed 12.42), 8-word line burst 21 (observed 20.69), and
     * non-cacheable STM write transaction setup 5 (observed setup ~5).
     * Cacheable WB write misses split by 32 B line segment; uncached writes
     * apply the decomposition to the whole register list. */
    uint32_t bus_stm_burst_cycles;       /* default 12 */
    uint32_t bus_stm_line_cycles;        /* default 21 */
    uint32_t bus_stm_setup_cycles;       /* default 5 */
    /* ARM926EJ-S 5-stage pipeline timing hazards.  Only active when
     * bus_model=1; 0 restores the legacy 1 cycle/instruction model.
     * cpu_taken_branch_cycles=2 is the refill penalty on top of the 1-cycle
     * branch issue (taken B/BL/BX total 3 cycles); cpu_load_use_cycles=1 is
     * the documented ARM9TDMI load-use interlock for LDR/LDRB/LDRH/etc and
     * LDM followed immediately by an instruction using the loaded register. */
    uint32_t cpu_pipeline_model;         /* default 1 */
    uint32_t cpu_taken_branch_cycles;    /* default 2 */
    uint32_t cpu_load_use_cycles;        /* default 1 */
} fidelity_config_t;

#define FIDELITY_BUS_WBUF_MAX 32u
/* Upper bound for per-instruction pipeline/beat cycle costs (keeps inline
 * 32-bit cycle_count_delta additions far from signed overflow). */
#define FIDELITY_MAX_CYCLE_COST 0x00FFFFFFu

extern fidelity_config_t fb_fidelity;
/* Incremented on every fidelity_init/reload so long-running CPU loops can
 * refresh cached pipeline config and reset transient hazard state. */
extern uint32_t fidelity_config_generation;

void fidelity_init(void);
void fidelity_reload(void);
void fidelity_close_trace(void);
void fidelity_open_trace(const char *path);
uint64_t fidelity_now_us(void);
void fidelity_delay_us(uint32_t us);

const char *fidelity_profile_name(fidelity_profile_t profile);

/* Append a JSONL event if FB_FIDELITY_TRACE is configured. */
void fidelity_trace(const char *event, const char *fmt, ...);

/* Human-readable one-line snapshot for headless diagnostics. */
void fidelity_snapshot(char *buf, size_t len);

#ifdef __cplusplus
}
#endif

#endif
