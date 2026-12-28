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
     * Architectural depth is not documented by ARM; configurable, max 32. */
    uint32_t bus_write_buffer_depth;
    /* Multi-register LDM/STM external burst timing for non-cacheable memory.
     * Real-device membench45 v2/v3 on Classic OS4.54.48 (120 MHz CPU)
     * measured uncached LDM2/4/8 extra over cached hits of ~28/20/23.5
     * cycles/block; LDM4/8 fit a fixed setup + per-word beat model
     * (~16 + 1*count cycles), while LDM2 stays near scalar cost.
     * min_words=0 disables burst modeling. */
    uint32_t bus_burst_min_words;      /* default 4 */
    uint32_t bus_burst_setup_cycles;   /* default 16 */
    uint32_t bus_burst_word_cycles;    /* default 2 */
    /* Cacheable load-hit service cost by access width (cycles added on top
     * of bus_cache_hit_cycles).  Calibrated by real-member membench45 v2/v3:
     * unrolled-8 4 KiB hit loops were word 3.64, half 4.57, byte 4.54
     * cycles/load with the model's 1 cycle/instruction baseline; integer
     * defaults 1/2/2.  Cached store hits keep using bus_cache_hit_cycles
     * until the store path is calibrated with an isolated probe. */
    uint32_t bus_cache_hit_word_cycles;  /* default 1 */
    uint32_t bus_cache_hit_half_cycles;  /* default 2 */
    uint32_t bus_cache_hit_byte_cycles;  /* default 2 */
} fidelity_config_t;

#define FIDELITY_BUS_WBUF_MAX 32u

extern fidelity_config_t fb_fidelity;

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
