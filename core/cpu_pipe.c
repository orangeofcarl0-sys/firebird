#include <string.h>

#include "cpu_pipe.h"
#include "fidelity.h"

static inline uint32_t rbit(unsigned r)
{
    return 1u << (r & 15u);
}

uint32_t cpu_pipe_fallback_prev_load;
uint32_t cpu_pipe_thumb_prev_load;
uint32_t cpu_pipe_seen_generation;

void cpu_pipe_reset_state(void)
{
    cpu_pipe_fallback_prev_load = 0;
    cpu_pipe_thumb_prev_load = 0;
}

void cpu_pipe_runtime_load(cpu_pipe_runtime_cfg_t *cfg)
{
    cfg->enabled = fb_fidelity.bus_model && fb_fidelity.cpu_pipeline_model;
    cfg->load_use_cycles = fb_fidelity.cpu_load_use_cycles;
    cfg->branch_penalty_cycles = fb_fidelity.cpu_taken_branch_cycles;
    if (cfg->load_use_cycles > FIDELITY_MAX_CYCLE_COST)
        cfg->load_use_cycles = FIDELITY_MAX_CYCLE_COST;
    if (cfg->branch_penalty_cycles > FIDELITY_MAX_CYCLE_COST)
        cfg->branch_penalty_cycles = FIDELITY_MAX_CYCLE_COST;
}

void cpu_pipe_runtime_begin(cpu_pipe_runtime_cfg_t *cfg)
{
    cpu_pipe_runtime_load(cfg);
    if (cpu_pipe_seen_generation &&
        cpu_pipe_seen_generation != fidelity_config_generation)
        cpu_pipe_reset_state();
    cpu_pipe_seen_generation = fidelity_config_generation;
}

int cpu_pipe_runtime_poll(cpu_pipe_runtime_cfg_t *cfg)
{
    if (cpu_pipe_seen_generation == fidelity_config_generation)
        return 0;
    cpu_pipe_seen_generation = fidelity_config_generation;
    cpu_pipe_runtime_load(cfg);
    cpu_pipe_reset_state();
    return 1;
}

uint32_t cpu_pipe_exception_refill_cycles(int type)
{
    /* Types 1..7 except reserved 5: UNDEFINED, SWI, PREFETCH_ABORT,
     * DATA_ABORT, IRQ, FIQ.  Reset (0) is handled separately. */
    if (type < 1 || type > 7 || type == 5)
        return 0;
    if (!fb_fidelity.bus_model || !fb_fidelity.cpu_pipeline_model)
        return 0;
    uint32_t pen = fb_fidelity.cpu_taken_branch_cycles;
    if (pen > FIDELITY_MAX_CYCLE_COST)
        pen = FIDELITY_MAX_CYCLE_COST;
    return pen;
}

int cpu_pipe_arm_cond_passed(uint32_t cond, int n, int z, int c, int v)
{
    int invert = (int)(cond & 1u);
    int r;
    switch ((cond >> 1) & 7u) {
        case 0: r = z; break;              /* EQ / NE */
        case 1: r = c; break;              /* CS / CC */
        case 2: r = n; break;              /* MI / PL */
        case 3: r = v; break;              /* VS / VC */
        case 4: r = c && !z; break;        /* HI / LS */
        case 5: r = (n == v); break;       /* GE / LT */
        case 6: r = !z && (n == v); break; /* GT / LE */
        default: return 1;                 /* AL (and 0xF special/uncond) */
    }
    return invert ? !r : r;
}

void cpu_pipe_arm_decode(uint32_t insn, cpu_pipe_info_t *out)
{
    memset(out, 0, sizeof(*out));

    /* cond=1111 special encodings (ARMv5): PLD is a no-op hint (not a
     * branch); BLX immediate is an unconditional branch; other cond=15
     * encodings are undefined and left invalid. */
    if ((insn >> 28) == 0xFu) {
        if ((insn & 0xFD70F000u) == 0xF550F000u) {
            out->valid = 1;
            return;
        }
        if ((insn & 0xFE000000u) == 0xFA000000u) {
            out->valid = 1;
            out->is_branch = 1;
            out->branch_uncond = 1;
            return;
        }
        return;
    }

    /* SWP / SWPB (disabled in JIT but decoded for fallback/interpreters). */
    if ((insn & 0x0FB00FF0u) == 0x01000090u) {
        unsigned data = (insn >> 12) & 15u;
        out->use_mask = rbit((insn >> 16) & 15u) | rbit(insn & 15u);
        if (data < 15u)
            out->load_mask = rbit(data);
        out->valid = 1;
        return;
    }

    /* Data processing / multiply / halfword / signed transfers (bits27:26=00). */
    if ((insn & 0x0C000000u) == 0x00000000u) {
        if ((insn & 0x0FC000F0u) == 0x00000090u) {
            /* MUL / MLA */
            out->use_mask = rbit(insn & 15u) | rbit((insn >> 8) & 15u);
            if (insn & (1u << 21))
                out->use_mask |= rbit((insn >> 12) & 15u);
            out->valid = 1;
        } else if ((insn & 0x0F8000F0u) == 0x00800090u) {
            /* UMULL / UMLAL / SMULL / SMLAL */
            out->use_mask = rbit(insn & 15u) | rbit((insn >> 8) & 15u);
            if (insn & (1u << 21))
                out->use_mask |= rbit((insn >> 12) & 15u) |
                                 rbit((insn >> 16) & 15u);
            out->valid = 1;
        } else if ((insn & 0x0E000090u) == 0x00000090u) {
            /* Halfword / signed byte / signed halfword / doubleword. */
            int is_load = (insn & (1u << 20)) != 0;
            int type = (int)((insn >> 5) & 3u); /* 1=H,2=SB/LDRD,3=SH/STRD */
            unsigned base = (insn >> 16) & 15u;
            unsigned data = (insn >> 12) & 15u;
            if (type == 0)
                return;
            out->use_mask = rbit(base);
            if (!(insn & (1u << 22)))
                out->use_mask |= rbit(insn & 15u);
            if (is_load) {
                if (data < 15u)
                    out->load_mask |= rbit(data);
            } else if (type == 1) {
                out->use_mask |= rbit(data);
            } else if (type == 2) {
                /* LDRD: bit20 is 0 in this encoding; loads Rd,Rd+1.
                 * Rt=14 would load PC (unpredictable per architecture). */
                if ((data & 1u) || data >= 14u) {
                    memset(out, 0, sizeof(*out));
                    return;
                }
                out->load_mask |= rbit(data) | rbit(data + 1u);
            } else {
                /* STRD: stores Rd,Rd+1 (even register pair, Rt<14). */
                if ((data & 1u) || data >= 14u) {
                    memset(out, 0, sizeof(*out));
                    return;
                }
                out->use_mask |= rbit(data) | rbit(data + 1u);
            }
            out->valid = 1;
            return;
        } else if ((insn & 0x0F900090u) == 0x01000080u) {
            /* ARMv5TE signed multiply/accumulate: SMULxy/SMLAxy/
             * SMULWy/SMLAWy/SMLALxy (interpreter fallback path). */
            int mtype = (int)((insn >> 21) & 3u);
            unsigned left = insn & 15u;
            unsigned right = (insn >> 8) & 15u;
            unsigned lo = (insn >> 12) & 15u;
            unsigned hi = (insn >> 16) & 15u;
            uint32_t use = rbit(left) | rbit(right);
            if (mtype == 0)
                use |= rbit(lo); /* SMLAxy accumulates */
            else if (mtype == 1) {
                if (!(insn & 0x20u))
                    use |= rbit(lo); /* SMLAWy accumulates */
            } else if (mtype == 2) {
                use |= rbit(lo) | rbit(hi); /* SMLALxy 64-bit acc */
            }
            out->use_mask = use;
            out->valid = 1;
            return;
        } else if ((insn & 0x0F900FF0u) == 0x01000050u) {
            /* ARMv5TE QADD/QSUB/QDADD/QDSUB saturated arithmetic. */
            out->use_mask = rbit(insn & 15u) | rbit((insn >> 16) & 15u);
            out->valid = 1;
            return;
        } else if ((insn & 0xFFF000F0u) == 0xE1200070u) {
            /* BKPT (no GPR source/dest; debugger trap in interpreter). */
            out->valid = 1;
            return;
        } else if ((insn & 0x0FFFFFD0u) == 0x012FFF10u) {
            /* BX / BLX Rm (bits27:26=00, bit25=0; checked before the
             * generic data-processing fallback). */
            out->use_mask = rbit(insn & 15u);
            out->valid = 1;
            out->is_branch = 1;
            out->branch_uncond = ((insn >> 28) == 0xEu);
            return;
        } else if ((insn & 0x0FBF0FFFu) == 0x010F0000u) {
            /* MRS Rd, PSR */
            out->valid = 1;
            return;
        } else if ((insn & 0x0FB0FFF0u) == 0x0120F000u ||
                   (insn & 0x0FB0F000u) == 0x0320F000u) {
            /* MSR PSR, Rm / #imm */
            if (!(insn & (1u << 25)))
                out->use_mask = rbit(insn & 15u);
            out->valid = 1;
            return;
        } else if ((insn & 0x0FFF0FF0u) == 0x016F0F10u) {
            /* CLZ Rd, Rm */
            out->use_mask = rbit(insn & 15u);
            out->valid = 1;
            return;
        } else if ((insn & 0x0D900000u) == 0x01000000u) {
            /* Unmatched misc-space encoding: ARM interpreter reaches
             * undefined_instruction(); keep invalid so fallback does not
             * charge branch/load-use metadata on top of exception refill. */
            return;
        } else {
            /* Data processing: (bits27:26=00, bit25 I). */
            int op = (int)((insn >> 21) & 15u);
            unsigned rn = (insn >> 16) & 15u;
            unsigned rm = insn & 15u;
            uint32_t use = 0;
            if (op != 13 && op != 15) /* MOV / MVN have no Rn operand */
                use |= rbit(rn);
            if (!(insn & (1u << 25))) { /* register operand */
                use |= rbit(rm);
                if (insn & (1u << 4)) /* register-specified shift amount */
                    use |= rbit((insn >> 8) & 15u);
            }
            out->use_mask = use;
            /* Data-processing writes to PC (e.g. MOV pc,lr / ADD pc,pc,rm)
             * are indirect branches; TST/TEQ/CMP/CMN never write Rd. */
            if (((insn >> 12) & 15u) == 15u &&
                op != 8 && op != 9 && op != 10 && op != 11) {
                out->is_branch = 1;
                out->branch_uncond = ((insn >> 28) == 0xEu);
            }
            out->valid = 1;
            return;
        }
    }

    /* Permanent undefined instruction space (UDF): must be rejected before
     * the single-data-transfer decoder would misclassify it (e.g.
     * 0xE7FFFFF0 looks like LDR PC,[PC,r0] but ARM interpreter treats it
     * as undefined_instruction()). */
    if ((insn & 0x0FF000F0u) == 0x07F000F0u)
        return;

    /* Single data transfer LDR/STR/LDRB/STRB (bits27:26=01). */
    if ((insn & 0x0C000000u) == 0x04000000u) {
        int is_load = (insn & (1u << 20)) != 0;
        unsigned base = (insn >> 16) & 15u;
        unsigned data = (insn >> 12) & 15u;
        uint32_t use = rbit(base);
        if (insn & (1u << 25)) /* register offset */
            use |= rbit(insn & 15u);
        if (is_load) {
            if (data < 15u)
                out->load_mask |= rbit(data);
            else {
                out->is_branch = 1;
                out->branch_uncond = ((insn >> 28) == 0xEu);
            }
        } else {
            use |= rbit(data);
        }
        out->use_mask = use;
        out->valid = 1;
        return;
    }

    /* Load/store multiple (bits27:26=10). */
    if ((insn & 0x0E000000u) == 0x08000000u) {
        int is_load = (insn & (1u << 20)) != 0;
        unsigned base = (insn >> 16) & 15u;
        uint32_t list = insn & 0xFFFFu;
        /* S-bit (bit22) LDM/STM^ changes user-bank/exception return but the
         * GPR use/load masks and PC-load branch semantics stay the same. */
        if (is_load) {
            out->use_mask = rbit(base);
            out->load_mask = list & 0x7FFFu; /* PC load is a branch */
            if (list & (1u << 15)) {
                out->is_branch = 1;
                out->branch_uncond = ((insn >> 28) == 0xEu);
            }
        } else {
            out->use_mask = rbit(base) | (list & 0x7FFFu);
        }
        out->valid = 1;
        return;
    }

    /* Branch / branch-and-link (bits27:26=10, bit25=1). */
    if ((insn & 0x0E000000u) == 0x0A000000u) {
        out->valid = 1;
        out->is_branch = 1;
        out->branch_uncond = ((insn >> 28) == 0xEu);
        return;
    }
}

void cpu_pipe_thumb_decode(uint16_t insn, cpu_pipe_info_t *out)
{
    memset(out, 0, sizeof(*out));
    uint32_t r0 = rbit(insn & 7u);          /* Rd/Rs bits2:0 */
    uint32_t r3 = rbit((insn >> 3) & 7u);   /* Rn/Rm bits5:3 */
    uint32_t r6 = rbit((insn >> 6) & 7u);   /* Rm/offset bits8:6 */
    uint32_t r8 = rbit((insn >> 8) & 7u);   /* Rd bits10:8 */
    uint8_t hb = (uint8_t)(insn >> 8);
    uint8_t class5 = (uint8_t)((insn >> 9) & 0x1Fu);

    /* Shift by immediate. */
    if (hb <= 0x17) {
        out->use_mask = r3;
        out->valid = 1;
        return;
    }
    /* ADD/SUB register or 3-bit immediate. */
    if (hb <= 0x1F) {
        out->use_mask = r3 | ((insn & 0x0400u) ? 0u : r6);
        out->valid = 1;
        return;
    }
    /* MOV/CMP/ADD/SUB immediate 8. */
    if (hb <= 0x3F) {
        out->use_mask = (hb >= 0x28) ? r8 : 0u;
        out->valid = 1;
        return;
    }
    /* ALU operations. */
    if (hb <= 0x43) {
        unsigned op = (insn >> 6) & 15u;
        /* NEG (0x9) and MVN (0xF) write Rd without reading its old value. */
        out->use_mask = (op == 0x9u || op == 0xFu) ? r3 : (r0 | r3);
        out->valid = 1;
        return;
    }
    /* High-register operations / BX/BLX. */
    if (hb == 0x44) {
        unsigned left = (unsigned)((insn >> 4) & 8u) | (insn & 7u);
        unsigned right = (insn >> 3) & 15u;
        out->use_mask = rbit(left) | rbit(right);
        out->valid = 1;
        return;
    }
    if (hb == 0x45 || hb == 0x46) {
        unsigned right = (insn >> 3) & 15u;
        out->use_mask = rbit(right);
        if (hb == 0x45) {
            unsigned left = (unsigned)((insn >> 4) & 8u) | (insn & 7u);
            out->use_mask |= rbit(left);
        }
        out->valid = 1;
        return;
    }
    if (hb == 0x47) {
        out->use_mask = rbit((insn >> 3) & 15u);
        out->valid = 1;
        out->is_branch = 1;
        out->branch_uncond = 1;
        return;
    }
    /* PC-relative load (high-byte 0x48..0x4F encodes Rd in bits10:8). */
    if (hb >= 0x48 && hb <= 0x4F) {
        out->load_mask = r8;
        out->valid = 1;
        return;
    }
    /* Load/store with register offset. */
    if (hb >= 0x50 && hb <= 0x5F) {
        int is_load = (class5 >= 11); /* LDRSB..LDRSH classes 11..15 */
        out->use_mask = r3 | r6;
        if (is_load)
            out->load_mask = r0;
        else
            out->use_mask |= r0;
        out->valid = 1;
        return;
    }
    /* Load/store word/byte/halfword immediate offset. */
    if (hb >= 0x60 && hb <= 0x8F) {
        int is_load = (hb & 8) != 0;
        out->use_mask = r3;
        if (is_load)
            out->load_mask = r0;
        else
            out->use_mask |= r0;
        out->valid = 1;
        return;
    }
    /* SP-relative load/store. */
    if (hb >= 0x90 && hb <= 0x9F) {
        int is_load = (hb & 8) != 0;
        out->use_mask = rbit(13);
        if (is_load)
            out->load_mask = r8;
        else
            out->use_mask |= r8;
        out->valid = 1;
        return;
    }
    /* ADD Rd, PC/SP, #imm */
    if (hb >= 0xA0 && hb <= 0xAF) {
        out->use_mask = (hb >= 0xA8) ? rbit(13) : 0u;
        out->valid = 1;
        return;
    }
    /* ADD/SUB SP, #imm */
    if (hb == 0xB0) {
        out->use_mask = rbit(13);
        out->valid = 1;
        return;
    }
    /* PUSH / POP */
    if (hb == 0xB4 || hb == 0xB5) {
        out->use_mask = rbit(13) | (insn & 0xFFu);
        if (insn & 0x100u)
            out->use_mask |= rbit(14);
        out->valid = 1;
        return;
    }
    if (hb == 0xBC || hb == 0xBD) {
        out->use_mask = rbit(13);
        out->load_mask = insn & 0xFFu;
        if (insn & 0x100u) {
            out->load_mask |= rbit(15);
            out->is_branch = 1;
            out->branch_uncond = 1;
        }
        out->valid = 1;
        return;
    }
    /* STMIA / LDMIA */
    if (hb >= 0xC0 && hb <= 0xCF) {
        int is_load = (hb & 8) != 0;
        out->use_mask = r8;
        if (is_load)
            out->load_mask = insn & 0xFFu;
        else
            out->use_mask |= insn & 0xFFu;
        out->valid = 1;
        return;
    }
    /* Conditional branches. */
    if (hb >= 0xD0 && hb <= 0xDD) {
        out->valid = 1;
        out->is_branch = 1; /* branch_uncond=0: conditional */
        return;
    }
    /* SWI */
    if (hb == 0xDF) {
        out->valid = 1;
        out->is_branch = 1;
        out->branch_uncond = 1;
        return;
    }
    /* Unconditional branch. */
    if (hb >= 0xE0 && hb <= 0xE7) {
        out->valid = 1;
        out->is_branch = 1;
        out->branch_uncond = 1;
        return;
    }
    /* BLX second half (ARM switch) / BL first & second halves. */
    if (hb >= 0xE8 && hb <= 0xEF) {
        out->valid = 1;
        out->is_branch = 1;
        out->branch_uncond = 1;
        return;
    }
    if (hb >= 0xF0 && hb <= 0xF7) {
        out->valid = 1;
        return;
    }
    if (hb >= 0xF8) {
        out->valid = 1;
        out->is_branch = 1;
        out->branch_uncond = 1;
        return;
    }
}
