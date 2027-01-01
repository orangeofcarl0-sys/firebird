#ifndef _WIN32
#define _POSIX_C_SOURCE 200809L
#endif

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifdef _WIN32
#include <windows.h>
#else
#include <time.h>
#endif

#include <stdbool.h>
#include "fidelity.h"
#include "bus_model.h"
#include "misc.h"
#include "mem.h"
#include "mmu.h"

fidelity_config_t fb_fidelity;
uint32_t fidelity_config_generation = 1u;

static int fidelity_initialized;
static FILE *fidelity_trace_fp;
static char fidelity_trace_path[1024];
static unsigned fidelity_trace_lines;

const char *fidelity_profile_name(fidelity_profile_t profile)
{
    switch (profile) {
        case FIDELITY_PROFILE_REAL31: return "real31";
        case FIDELITY_PROFILE_REAL45: return "real45";
        case FIDELITY_PROFILE_IDEAL:
        default: return "ideal";
    }
}

uint64_t fidelity_now_us(void)
{
#ifdef _WIN32
    LARGE_INTEGER freq, now;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&now);
    if (freq.QuadPart <= 0)
        return 0;
    return (uint64_t)((now.QuadPart * 1000000ULL) / (uint64_t)freq.QuadPart);
#else
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        return 0;
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)(ts.tv_nsec / 1000);
#endif
}

static uint32_t fidelity_env_u32(const char *name, uint32_t fallback)
{
    const char *s = getenv(name);
    if (!s || !*s)
        return fallback;
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 0);
    if (end == s || (end && *end != '\0'))
        return fallback;
    return (uint32_t)v;
}

static void fidelity_apply_profile(fidelity_config_t *cfg, fidelity_profile_t profile)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->profile = profile;
    cfg->pace_us = 1000;
    /* LCD DMA contention model defaults (disabled unless env enables it). */
    cfg->lcd_dma_model = 0;
    cfg->lcd_dma_lo = 0x11FDA800u;
    cfg->lcd_dma_hi = 0x12000000u;
    cfg->lcd_dma_fifo_words = 16;
    cfg->lcd_dma_burst_gap_ns = 2000;
    /* Simulation-level bus/cache model defaults (off until enabled). */
    cfg->bus_model = 0;
    cfg->bus_line_words = 8;
    cfg->bus_cache_sets = 64;
    cfg->bus_cache_ways = 4;
    cfg->bus_cache_hit_cycles = 0;
    /* Jointly fitted to controlled membench45 v2/v3 same-instruction loops
     * with the ARM926 pipeline model: base 1 cycle/instr + taken branch +2
     * + load-use interlock +1.  cached word hit 3.64 cycles/load -> scalar
     * hit width cost 0 (load-use accounts for the latency), half/byte
     * ~4.55 -> +1; scan linefill 18 reproduces 64 KiB scan 46.6 cycles/block
     * (pred 46) and stride hit/miss curves; uncached scalar read 17 (166.5
     * real vs 164 pred); same-value load+store gives uncached write 11
     * (248.9 real vs 252 pred).  Cached store write hits use only base
     * plus STM beats; cold cached write misses are no-write-allocate and use
     * bus_cache_write_miss_cycles / STM line-segment burst decomposition
     * via the write buffer (membench46 v1-v4, membench47 v1). */
    cfg->bus_line_fill_cycles = 18;
    cfg->bus_line_writeback_cycles = 29;
    cfg->bus_uncached_read_cycles = 17;
    cfg->bus_uncached_write_cycles = 11;
    cfg->bus_icache_line_words = 8;
    cfg->bus_icache_sets = 128;
    cfg->bus_icache_ways = 4;
    /* ARM926 write buffer: real membench46 v4 cold store-burst calibration
     * fits a 4-entry FIFO (depth 4); set depth=0 to restore synchronous
     * legacy timing. */
    cfg->bus_write_buffer_depth = 4;
    /* LDM/STM burst timing default calibrated from real membench45; disable
     * with FB_FIDELITY_BUS_BURST_MIN_WORDS=0. */
    cfg->bus_burst_min_words = 4;
    cfg->bus_burst_setup_cycles = 15;
    /* word=2 + pipeline load-use interlock and cacheable LDM beats jointly
     * reproduce real LDM4/8 absolute blocks and uncached-vs-cached deltas. */
    cfg->bus_burst_word_cycles = 2;
    cfg->bus_cache_hit_word_cycles = 0;
    cfg->bus_cache_hit_half_cycles = 1;
    cfg->bus_cache_hit_byte_cycles = 1;
    cfg->bus_cache_ldm_beat_cycles = 1;
    cfg->bus_cache_write_miss_cycles = 6;
    cfg->bus_stm_burst_cycles = 12;
    cfg->bus_stm_line_cycles = 21;
    cfg->bus_stm_setup_cycles = 5;
    cfg->cpu_pipeline_model = 1;
    cfg->cpu_taken_branch_cycles = 2;
    cfg->cpu_load_use_cycles = 1;

    switch (profile) {
        case FIDELITY_PROFILE_REAL31:
            /* p50 values measured on official 3.10.392 (Classic Clickpad). */
            cfg->usb_echo_rtt_us = 3300;
            cfg->usb_chunk_rtt_us = 2400;
            cfg->usb_urb_timeout_ms = 30000;
            cfg->usb_out_backpressure = 1;
            cfg->usbip_poll_us = 1000;
            /* Calibrated against real 3.1 PUT/GET/DELETE measurements
             * (RUN 2026-12-24); tune with FB_FIDELITY_NAND_* overrides.
             * Read delay default 0: READ0 is issued very frequently during
             * boot (tens of thousands of events); calibrate separately. */
            cfg->nand_read_delay_us = 0;
            cfg->nand_page_program_us = 500;
            cfg->nand_block_erase_us = 8000;
            break;
        case FIDELITY_PROFILE_REAL45:
            /* R3 calibration from Gate F4 real OS4.54.48 host baseline runs
             * (docs/real_evidence/cx454_m4_23_sprint7_f4_hw_baseline_run{1,2}):
             * ECHO RTT p50 3.528/3.501 ms, PUT 252B chunk RTT p50
             * 3.114/3.118 ms.  NAND/LCD keep the shared baseline values until
             * direct NAND busy/GC and LCD underflow probes are available. */
            cfg->usb_echo_rtt_us = 3515;
            cfg->usb_chunk_rtt_us = 3116;
            cfg->usb_urb_timeout_ms = 30000;
            cfg->usb_out_backpressure = 1;
            cfg->usbip_poll_us = 1000;
            cfg->nand_read_delay_us = 0;
            cfg->nand_page_program_us = 500;
            cfg->nand_block_erase_us = 8000;
            /* Real v14 perfbench measured both the 16bpp UI buffer
             * 0x11FDA800..0x12000000 and the 4bpp gray buffer
             * 0x11FB5000..0x11FDA800 as equally slow (20x38400 word reads:
             * 5146 ticks vs 1542 cached), so cover the whole region.
             * NOTE: uncached_access_ns is only a legacy phenomenological
             * knob: a 143 ns/word effective value was tried and rejected
             * because it conflates cache/TLB, SDRAM burst, bus arbitration,
             * LCD DMA, and base CPU CPI into one constant. Keep the old
             * placeholder until a layered MMU/cache/bus/DMA model is built
             * and calibrated against multiple access patterns. */
            cfg->uncached_lo = 0x11FB5000;
            cfg->uncached_hi = 0x12000000;
            cfg->uncached_access_ns = 20;
            break;
        case FIDELITY_PROFILE_IDEAL:
        default:
            /* Zero delays = upstream Firebird behaviour. */
            break;
    }
}

static fidelity_profile_t fidelity_parse_profile(const char *s)
{
    if (!s || !*s || strcmp(s, "ideal") == 0)
        return FIDELITY_PROFILE_IDEAL;
    if (strcmp(s, "real31") == 0)
        return FIDELITY_PROFILE_REAL31;
    if (strcmp(s, "real45") == 0)
        return FIDELITY_PROFILE_REAL45;
    fprintf(stderr, "fidelity: unknown profile '%s', using ideal\n", s);
    return FIDELITY_PROFILE_IDEAL;
}

void fidelity_close_trace(void)
{
    if (fidelity_trace_fp) {
        fflush(fidelity_trace_fp);
        fclose(fidelity_trace_fp);
        fidelity_trace_fp = NULL;
    }
}

void fidelity_open_trace(const char *path)
{
    fidelity_close_trace();
    fidelity_trace_path[0] = '\0';
    fidelity_trace_lines = 0;
    if (!path || !*path)
        return;
    snprintf(fidelity_trace_path, sizeof(fidelity_trace_path), "%s", path);
    fidelity_trace_fp = fopen(fidelity_trace_path, "w");
    if (!fidelity_trace_fp)
        fprintf(stderr, "fidelity: cannot open trace '%s'\n",
                fidelity_trace_path);
}

void fidelity_init(void)
{
    if (fidelity_initialized)
        return;
    fidelity_initialized = 1;

    fidelity_profile_t profile =
        fidelity_parse_profile(getenv("FB_FIDELITY_PROFILE"));
    fidelity_apply_profile(&fb_fidelity, profile);

    /* Per-knob env overrides for experiments without rebuilding. */
    fb_fidelity.usb_prime_delay_us = fidelity_env_u32(
        "FB_FIDELITY_USB_PRIME_US", fb_fidelity.usb_prime_delay_us);
    fb_fidelity.usb_complete_delay_us = fidelity_env_u32(
        "FB_FIDELITY_USB_COMPLETE_US", fb_fidelity.usb_complete_delay_us);
    fb_fidelity.usb_echo_rtt_us = fidelity_env_u32(
        "FB_FIDELITY_USB_ECHO_RTT_US", fb_fidelity.usb_echo_rtt_us);
    fb_fidelity.usb_chunk_rtt_us = fidelity_env_u32(
        "FB_FIDELITY_USB_CHUNK_RTT_US", fb_fidelity.usb_chunk_rtt_us);
    fb_fidelity.usb_urb_timeout_ms = fidelity_env_u32(
        "FB_FIDELITY_USB_URB_TIMEOUT_MS", fb_fidelity.usb_urb_timeout_ms);
    fb_fidelity.usb_out_backpressure = fidelity_env_u32(
        "FB_FIDELITY_USB_OUT_BACKPRESSURE", fb_fidelity.usb_out_backpressure);
    fb_fidelity.usb_prime_drop_after = fidelity_env_u32(
        "FB_FIDELITY_USB_DROP_PRIME_AFTER",
        fb_fidelity.usb_prime_drop_after);
    fb_fidelity.usbip_poll_us = fidelity_env_u32(
        "FB_FIDELITY_USBIP_POLL_US", fb_fidelity.usbip_poll_us);
    fb_fidelity.usb_td_error_after = fidelity_env_u32(
        "FB_FIDELITY_USB_TD_ERROR_AFTER", fb_fidelity.usb_td_error_after);
    fb_fidelity.usb_td_error_flags = fidelity_env_u32(
        "FB_FIDELITY_USB_TD_ERROR_FLAGS", fb_fidelity.usb_td_error_flags);
    fb_fidelity.nand_read_delay_us = fidelity_env_u32(
        "FB_FIDELITY_NAND_READ_US", fb_fidelity.nand_read_delay_us);
    fb_fidelity.nand_page_program_us = fidelity_env_u32(
        "FB_FIDELITY_NAND_PAGE_PROGRAM_US", fb_fidelity.nand_page_program_us);
    fb_fidelity.nand_block_erase_us = fidelity_env_u32(
        "FB_FIDELITY_NAND_ERASE_US", fb_fidelity.nand_block_erase_us);
    fb_fidelity.nand_gc_pause_us = fidelity_env_u32(
        "FB_FIDELITY_NAND_GC_US", fb_fidelity.nand_gc_pause_us);
    fb_fidelity.nand_low_free_bytes = fidelity_env_u32(
        "FB_FIDELITY_NAND_LOW_FREE_BYTES", fb_fidelity.nand_low_free_bytes);
    fb_fidelity.lcd_scanline_us = fidelity_env_u32(
        "FB_FIDELITY_LCD_SCANLINE_US", fb_fidelity.lcd_scanline_us);
    fb_fidelity.lcd_dma_model = fidelity_env_u32(
        "FB_FIDELITY_LCD_DMA", fb_fidelity.lcd_dma_model);
    fb_fidelity.lcd_dma_lo = fidelity_env_u32(
        "FB_FIDELITY_LCD_DMA_LO", fb_fidelity.lcd_dma_lo);
    fb_fidelity.lcd_dma_hi = fidelity_env_u32(
        "FB_FIDELITY_LCD_DMA_HI", fb_fidelity.lcd_dma_hi);
    fb_fidelity.lcd_dma_fifo_words = fidelity_env_u32(
        "FB_FIDELITY_LCD_FIFO_WORDS", fb_fidelity.lcd_dma_fifo_words);
    fb_fidelity.lcd_dma_burst_gap_ns = fidelity_env_u32(
        "FB_FIDELITY_LCD_BURST_GAP_NS",
        fb_fidelity.lcd_dma_burst_gap_ns);
    fb_fidelity.uncached_lo = fidelity_env_u32(
        "FB_FIDELITY_UNCACHED_LO", fb_fidelity.uncached_lo);
    fb_fidelity.uncached_hi = fidelity_env_u32(
        "FB_FIDELITY_UNCACHED_HI", fb_fidelity.uncached_hi);
    fb_fidelity.uncached_access_ns = fidelity_env_u32(
        "FB_FIDELITY_UNCACHED_NS", fb_fidelity.uncached_access_ns);
    fb_fidelity.apd_timeout_ms = fidelity_env_u32(
        "FB_FIDELITY_APD_TIMEOUT_MS", fb_fidelity.apd_timeout_ms);
    fb_fidelity.pace_us = fidelity_env_u32(
        "FB_FIDELITY_PACE_US", fb_fidelity.pace_us);
    fb_fidelity.bus_model = fidelity_env_u32(
        "FB_FIDELITY_BUS_MODEL", fb_fidelity.bus_model);
    fb_fidelity.bus_line_words = fidelity_env_u32(
        "FB_FIDELITY_BUS_LINE_WORDS", fb_fidelity.bus_line_words);
    fb_fidelity.bus_cache_sets = fidelity_env_u32(
        "FB_FIDELITY_BUS_CACHE_SETS", fb_fidelity.bus_cache_sets);
    fb_fidelity.bus_cache_ways = fidelity_env_u32(
        "FB_FIDELITY_BUS_CACHE_WAYS", fb_fidelity.bus_cache_ways);
    fb_fidelity.bus_cache_hit_cycles = fidelity_env_u32(
        "FB_FIDELITY_BUS_HIT_CYCLES", fb_fidelity.bus_cache_hit_cycles);
    fb_fidelity.bus_line_fill_cycles = fidelity_env_u32(
        "FB_FIDELITY_BUS_FILL_CYCLES", fb_fidelity.bus_line_fill_cycles);
    fb_fidelity.bus_line_writeback_cycles = fidelity_env_u32(
        "FB_FIDELITY_BUS_WRITEBACK_CYCLES",
        fb_fidelity.bus_line_writeback_cycles);
    fb_fidelity.bus_uncached_read_cycles = fidelity_env_u32(
        "FB_FIDELITY_BUS_UNCACHED_READ_CYCLES",
        fb_fidelity.bus_uncached_read_cycles);
    fb_fidelity.bus_uncached_write_cycles = fidelity_env_u32(
        "FB_FIDELITY_BUS_UNCACHED_WRITE_CYCLES",
        fb_fidelity.bus_uncached_write_cycles);
    fb_fidelity.bus_icache_line_words = fidelity_env_u32(
        "FB_FIDELITY_BUS_ICACHE_LINE_WORDS",
        fb_fidelity.bus_icache_line_words);
    fb_fidelity.bus_icache_sets = fidelity_env_u32(
        "FB_FIDELITY_BUS_ICACHE_SETS", fb_fidelity.bus_icache_sets);
    fb_fidelity.bus_icache_ways = fidelity_env_u32(
        "FB_FIDELITY_BUS_ICACHE_WAYS", fb_fidelity.bus_icache_ways);
    fb_fidelity.bus_write_buffer_depth = fidelity_env_u32(
        "FB_FIDELITY_BUS_WBUF_DEPTH", fb_fidelity.bus_write_buffer_depth);
    fb_fidelity.bus_burst_min_words = fidelity_env_u32(
        "FB_FIDELITY_BUS_BURST_MIN_WORDS", fb_fidelity.bus_burst_min_words);
    fb_fidelity.bus_burst_setup_cycles = fidelity_env_u32(
        "FB_FIDELITY_BUS_BURST_SETUP_CYCLES",
        fb_fidelity.bus_burst_setup_cycles);
    fb_fidelity.bus_burst_word_cycles = fidelity_env_u32(
        "FB_FIDELITY_BUS_BURST_WORD_CYCLES",
        fb_fidelity.bus_burst_word_cycles);
    fb_fidelity.bus_cache_hit_word_cycles = fidelity_env_u32(
        "FB_FIDELITY_BUS_HIT_WORD_CYCLES",
        fb_fidelity.bus_cache_hit_word_cycles);
    fb_fidelity.bus_cache_hit_half_cycles = fidelity_env_u32(
        "FB_FIDELITY_BUS_HIT_HALF_CYCLES",
        fb_fidelity.bus_cache_hit_half_cycles);
    fb_fidelity.bus_cache_hit_byte_cycles = fidelity_env_u32(
        "FB_FIDELITY_BUS_HIT_BYTE_CYCLES",
        fb_fidelity.bus_cache_hit_byte_cycles);
    fb_fidelity.bus_cache_ldm_beat_cycles = fidelity_env_u32(
        "FB_FIDELITY_BUS_LDM_BEAT_CYCLES",
        fb_fidelity.bus_cache_ldm_beat_cycles);
    fb_fidelity.bus_cache_write_miss_cycles = fidelity_env_u32(
        "FB_FIDELITY_BUS_CACHE_WRITE_MISS_CYCLES",
        fb_fidelity.bus_cache_write_miss_cycles);
    fb_fidelity.bus_stm_burst_cycles = fidelity_env_u32(
        "FB_FIDELITY_BUS_STM_BURST_CYCLES",
        fb_fidelity.bus_stm_burst_cycles);
    fb_fidelity.bus_stm_line_cycles = fidelity_env_u32(
        "FB_FIDELITY_BUS_STM_LINE_CYCLES",
        fb_fidelity.bus_stm_line_cycles);
    fb_fidelity.bus_stm_setup_cycles = fidelity_env_u32(
        "FB_FIDELITY_BUS_STM_SETUP_CYCLES",
        fb_fidelity.bus_stm_setup_cycles);
    fb_fidelity.cpu_pipeline_model = fidelity_env_u32(
        "FB_FIDELITY_CPU_PIPELINE_MODEL",
        fb_fidelity.cpu_pipeline_model);
    fb_fidelity.cpu_taken_branch_cycles = fidelity_env_u32(
        "FB_FIDELITY_CPU_BRANCH_CYCLES",
        fb_fidelity.cpu_taken_branch_cycles);
    fb_fidelity.cpu_load_use_cycles = fidelity_env_u32(
        "FB_FIDELITY_CPU_LOAD_USE_CYCLES",
        fb_fidelity.cpu_load_use_cycles);
    if (fb_fidelity.bus_cache_hit_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.bus_cache_hit_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.bus_line_fill_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.bus_line_fill_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.bus_line_writeback_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.bus_line_writeback_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.bus_uncached_read_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.bus_uncached_read_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.bus_uncached_write_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.bus_uncached_write_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.bus_cache_hit_word_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.bus_cache_hit_word_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.bus_cache_hit_half_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.bus_cache_hit_half_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.bus_cache_hit_byte_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.bus_cache_hit_byte_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.bus_burst_setup_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.bus_burst_setup_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.bus_burst_word_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.bus_burst_word_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.bus_cache_ldm_beat_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.bus_cache_ldm_beat_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.bus_cache_write_miss_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.bus_cache_write_miss_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.bus_stm_burst_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.bus_stm_burst_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.bus_stm_line_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.bus_stm_line_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.bus_stm_setup_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.bus_stm_setup_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.cpu_taken_branch_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.cpu_taken_branch_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.cpu_load_use_cycles > FIDELITY_MAX_CYCLE_COST)
        fb_fidelity.cpu_load_use_cycles = FIDELITY_MAX_CYCLE_COST;
    if (fb_fidelity.cpu_pipeline_model > 1u)
        fb_fidelity.cpu_pipeline_model = 1u;
    /* Invalid env threshold would make saved snapshots reject the config;
     * fall back to the default 4-word burst threshold. */
    if (fb_fidelity.bus_burst_min_words > 16u)
        fb_fidelity.bus_burst_min_words = 4u;

    const char *trace_path = getenv("FB_FIDELITY_TRACE");
    if (trace_path && *trace_path)
        fidelity_open_trace(trace_path);
}

void fidelity_delay_us(uint32_t us)
{
    if (!us)
        return;
#ifdef _WIN32
    Sleep((us + 999) / 1000);
#else
    struct timespec ts;
    ts.tv_sec = us / 1000000;
    ts.tv_nsec = (long)(us % 1000000) * 1000L;
    nanosleep(&ts, NULL);
#endif
}

static int fidelity_bus_cfg_differs(const fidelity_config_t *a,
                                    const fidelity_config_t *b)
{
    return a->bus_model != b->bus_model ||
           a->bus_line_words != b->bus_line_words ||
           a->bus_cache_sets != b->bus_cache_sets ||
           a->bus_cache_ways != b->bus_cache_ways ||
           a->bus_cache_hit_cycles != b->bus_cache_hit_cycles ||
           a->bus_line_fill_cycles != b->bus_line_fill_cycles ||
           a->bus_line_writeback_cycles != b->bus_line_writeback_cycles ||
           a->bus_uncached_read_cycles != b->bus_uncached_read_cycles ||
           a->bus_uncached_write_cycles != b->bus_uncached_write_cycles ||
           a->bus_icache_line_words != b->bus_icache_line_words ||
           a->bus_icache_sets != b->bus_icache_sets ||
           a->bus_icache_ways != b->bus_icache_ways ||
           a->bus_write_buffer_depth != b->bus_write_buffer_depth ||
           a->bus_burst_min_words != b->bus_burst_min_words ||
           a->bus_burst_setup_cycles != b->bus_burst_setup_cycles ||
           a->bus_burst_word_cycles != b->bus_burst_word_cycles ||
           a->bus_cache_hit_word_cycles != b->bus_cache_hit_word_cycles ||
           a->bus_cache_hit_half_cycles != b->bus_cache_hit_half_cycles ||
           a->bus_cache_hit_byte_cycles != b->bus_cache_hit_byte_cycles ||
           a->bus_cache_ldm_beat_cycles != b->bus_cache_ldm_beat_cycles ||
           a->bus_cache_write_miss_cycles != b->bus_cache_write_miss_cycles ||
           a->bus_stm_burst_cycles != b->bus_stm_burst_cycles ||
           a->bus_stm_line_cycles != b->bus_stm_line_cycles ||
           a->bus_stm_setup_cycles != b->bus_stm_setup_cycles ||
           a->cpu_pipeline_model != b->cpu_pipeline_model ||
           a->cpu_taken_branch_cycles != b->cpu_taken_branch_cycles ||
           a->cpu_load_use_cycles != b->cpu_load_use_cycles;
}

static int fidelity_pipeline_cfg_differs(const fidelity_config_t *a,
                                         const fidelity_config_t *b)
{
    return a->bus_model != b->bus_model ||
           a->cpu_pipeline_model != b->cpu_pipeline_model ||
           a->cpu_taken_branch_cycles != b->cpu_taken_branch_cycles ||
           a->cpu_load_use_cycles != b->cpu_load_use_cycles;
}

void fidelity_reload(void)
{
    fidelity_config_t old = fb_fidelity;
    fidelity_close_trace();
    fidelity_initialized = 0;
    memset(&fb_fidelity, 0, sizeof(fb_fidelity));
    fidelity_init();
    int pipe_changed = fidelity_pipeline_cfg_differs(&old, &fb_fidelity);
    if (fidelity_bus_cfg_differs(&old, &fb_fidelity)) {
        /* Cache tags/maps were built under the old geometry/policy; reset
         * model state and refresh guest action flags / VA attributes. */
        fidelity_bus_reset();
        memory_fidelity_reload();
        addr_cache_flush();
    }
    if (pipe_changed)
        fidelity_config_generation++;
}

static void fidelity_json_string(FILE *f, const char *s)
{
    fputc('"', f);
    for (; s && *s; s++) {
        unsigned char c = (unsigned char)*s;
        switch (c) {
            case '"': fputs("\\\"", f); break;
            case '\\': fputs("\\\\", f); break;
            case '\n': fputs("\\n", f); break;
            case '\r': fputs("\\r", f); break;
            case '\t': fputs("\\t", f); break;
            default:
                if (c < 0x20)
                    fprintf(f, "\\u%04x", c);
                else
                    fputc(c, f);
                break;
        }
    }
    fputc('"', f);
}

void fidelity_trace(const char *event, const char *fmt, ...)
{
    fidelity_init();
    if (!fidelity_trace_fp)
        return;

    char detail[512];
    detail[0] = '\0';
    if (fmt) {
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(detail, sizeof(detail), fmt, ap);
        va_end(ap);
    }

    fprintf(fidelity_trace_fp, "{\"t_us\":%llu,\"event\":",
            (unsigned long long)fidelity_now_us());
    fidelity_json_string(fidelity_trace_fp, event ? event : "");
    fputs(",\"detail\":", fidelity_trace_fp);
    fidelity_json_string(fidelity_trace_fp, detail);
    fputs("}\n", fidelity_trace_fp);
    if ((++fidelity_trace_lines & 255) == 0)
        fflush(fidelity_trace_fp);
}

void fidelity_snapshot(char *buf, size_t len)
{
    fidelity_init();
    if (!buf || !len)
        return;
    int written = snprintf(buf, len,
             "profile=%s usb_prime_us=%u usb_complete_us=%u usb_echo_us=%u "
             "usb_chunk_us=%u usb_timeout_ms=%u usb_backpressure=%u "
             "usb_drop_prime_after=%u usbip_poll_us=%u usb_td_error_after=%u usb_td_error_flags=%02x nand_read_us=%u nand_page_us=%u nand_erase_us=%u nand_gc_us=%u "
             "lcd_scanline_us=%u uncached_lo=%08x uncached_hi=%08x uncached_ns=%u apd_ms=%u pace_us=%u "
             "pmu_load=%08x pmu_clocks=%08x pmu_suspect=%u trace=%s",
             fidelity_profile_name(fb_fidelity.profile),
             fb_fidelity.usb_prime_delay_us,
             fb_fidelity.usb_complete_delay_us,
             fb_fidelity.usb_echo_rtt_us,
             fb_fidelity.usb_chunk_rtt_us,
             fb_fidelity.usb_urb_timeout_ms,
             fb_fidelity.usb_out_backpressure,
             fb_fidelity.usb_prime_drop_after,
             fb_fidelity.usbip_poll_us,
             fb_fidelity.usb_td_error_after,
             fb_fidelity.usb_td_error_flags,
             fb_fidelity.nand_read_delay_us,
             fb_fidelity.nand_page_program_us,
             fb_fidelity.nand_block_erase_us,
             fb_fidelity.nand_gc_pause_us,
             fb_fidelity.lcd_scanline_us,
             fb_fidelity.uncached_lo,
             fb_fidelity.uncached_hi,
             fb_fidelity.uncached_access_ns,
             fb_fidelity.apd_timeout_ms,
             fb_fidelity.pace_us,
             pmu.clocks_load,
             pmu.clocks,
             pmu.clocks_suspect_count,
             fidelity_trace_fp ? fidelity_trace_path : "-");
    if (written < 0 || (size_t)written >= len)
        return;
    size_t n = (size_t)written;
    if (n + 1 < len) {
        buf[n++] = ' ';
        fidelity_bus_snapshot(buf + n, len - n);
    }
}
