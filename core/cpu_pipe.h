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

#ifdef __cplusplus
}
#endif

#endif
