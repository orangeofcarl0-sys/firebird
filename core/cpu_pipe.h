#ifndef CPU_PIPE_H
#define CPU_PIPE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ARM926EJ-S 5-stage pipeline hazard metadata (timing-only).
 *
 * The decoder is used by the x86_64 JIT at translation time and by the Thumb
 * interpreter at execution time to detect the documented ARM9TDMI load-use
 * interlock (a load immediately followed by an instruction that actually uses
 * one of the loaded registers).  It has no functional/state effect on guest
 * execution. */
typedef struct cpu_pipe_info {
    uint32_t use_mask;       /* GPRs read by this instruction (bit r) */
    uint32_t load_mask;      /* GPRs written by a load/LDM/POP (bit r) */
    uint8_t  valid;          /* instruction decoded by this helper */
    uint8_t  is_branch;      /* B/BL/BX/BLX/PC-writing transfer */
    uint8_t  branch_uncond;  /* branch takes the taken path when executed */
} cpu_pipe_info_t;

void cpu_pipe_arm_decode(uint32_t insn, cpu_pipe_info_t *out);
void cpu_pipe_thumb_decode(uint16_t insn, cpu_pipe_info_t *out);

/* ARM condition-code evaluation using the individual CPSR flag bits. */
int cpu_pipe_arm_cond_passed(uint32_t cond, int n, int z, int c, int v);

/* R5: exception-entry pipeline refill for UND/SWI/PABT/DABT/IRQ/FIQ.
 * ARM926EJ-S exception entry refills the execute pipeline for all six
 * exception classes; the cadence uses cpu_taken_branch_cycles and is only
 * charged when bus_model && cpu_pipeline_model are enabled.  Returns 0 for
 * EX_RESET and invalid/reserved vectors. */
uint32_t cpu_pipe_exception_refill_cycles(int type);

/* Runtime load-use state for the non-JIT ARM fallback path and the Thumb
 * interpreter (the x86_64 JIT keeps its state in %r14d).  Reset on mode
 * switches/exceptions and at JIT entry. */
extern uint32_t cpu_pipe_fallback_prev_load;
extern uint32_t cpu_pipe_thumb_prev_load;
/* Shared last-seen fidelity pipeline config generation for ARM/Thumb loops. */
extern uint32_t cpu_pipe_seen_generation;
void cpu_pipe_reset_state(void);

/* Shared runtime config snapshot + generation refresh used by the ARM
 * fallback loop and Thumb interpreter (the x86_64 JIT bakes config at
 * translation time and keeps live load-use state in %r14d).
 *   load()  - read/clamp fb_fidelity pipeline fields.
 *   begin() - initial loop entry: load, reset transient state only if a
 *             previous generation was seen and changed, then record gen.
 *   poll()  - per-iteration refresh: on generation change record gen,
 *             reload cfg, reset transient hazards; returns 1 if changed. */
typedef struct cpu_pipe_runtime_cfg {
    int enabled;
    uint32_t load_use_cycles;
    uint32_t branch_penalty_cycles;
} cpu_pipe_runtime_cfg_t;

void cpu_pipe_runtime_load(cpu_pipe_runtime_cfg_t *cfg);
void cpu_pipe_runtime_begin(cpu_pipe_runtime_cfg_t *cfg);
int cpu_pipe_runtime_poll(cpu_pipe_runtime_cfg_t *cfg);

#ifdef __cplusplus
}
#endif

#endif
