/*
 * pid_regs.h — SINH TỰ ĐỘNG bởi model/regmap.py — không sửa tay; sửa regmap.py rồi chạy lại.
 * Register map PID Engine, xem docs/regmap.md.
 */
#ifndef PID_REGS_H
#define PID_REGS_H

#include <stdint.h>

#define PID_BASE_ADDR        0x00020000u
#define PID_CH_STRIDE        0x40u
#define PID_ID_VALUE         0x50494411u
#define PID_CYC_PER_CH       14u     /* CYCLE_LAST = PID_CYC_PER_CH x số kênh bật */

/* Offset khối chung */
#define PID_OFF_CTRL             0x00u
#define PID_OFF_STATUS           0x04u
#define PID_OFF_CYCLE_LAST       0x08u
#define PID_OFF_ID               0x0Cu
#define PID_OFF_EXT_CTRL         0x20u
#define PID_OFF_FF0              0x24u
#define PID_OFF_FF1              0x28u
#define PID_OFF_FF2              0x2Cu
#define PID_OFF_EXT_STATUS       0x30u

/* Offset trong một kênh */
#define PID_CH_OFF_KP            0x00u
#define PID_CH_OFF_KI_TS         0x04u
#define PID_CH_OFF_KD_A          0x08u
#define PID_CH_OFF_KD_B          0x0Cu
#define PID_CH_OFF_OUT_MAX       0x10u
#define PID_CH_OFF_OUT_MIN       0x14u
#define PID_CH_OFF_I_MAX         0x18u
#define PID_CH_OFF_I_MIN         0x1Cu
#define PID_CH_OFF_SP            0x20u
#define PID_CH_OFF_MEAS          0x24u
#define PID_CH_OFF_OUT           0x28u
#define PID_CH_OFF_I_STATE       0x2Cu
#define PID_CH_OFF_D_STATE       0x30u
#define PID_CH_OFF_Y_PREV        0x34u
#define PID_CH_OFF_P_DBG         0x38u
#define PID_CH_OFF_E_PREV        0x3Cu

/* Offset trong một kênh, bank 1 (EXT_CTRL.BANK = 1) */
#define PID_CHX_OFF_BETA         0x00u
#define PID_CHX_OFF_SLEW_R       0x04u
#define PID_CHX_OFF_U_PREV       0x08u

/* Kênh */
#define PID_CH_ROLL               0u
#define PID_CH_PITCH              1u
#define PID_CH_YAW                2u

/* Bit field */
#define PID_CTRL_START_SHIFT           0u
#define PID_CTRL_START                 0x00000001u
#define PID_CTRL_SOFT_RST_SHIFT        1u
#define PID_CTRL_SOFT_RST              0x00000002u
#define PID_CTRL_CH_EN_SHIFT           4u
#define PID_CTRL_CH_EN                 0x00000070u
#define PID_CTRL_AW_EN_SHIFT           8u
#define PID_CTRL_AW_EN                 0x00000700u
#define PID_CTRL_D_SRC_SHIFT           12u
#define PID_CTRL_D_SRC                 0x00007000u
#define PID_STATUS_BUSY_SHIFT          0u
#define PID_STATUS_BUSY                0x00000001u
#define PID_STATUS_DONE_SHIFT          1u
#define PID_STATUS_DONE                0x00000002u
#define PID_STATUS_START_ERR_SHIFT     2u
#define PID_STATUS_START_ERR           0x00000004u
#define PID_STATUS_WERR_SHIFT          3u
#define PID_STATUS_WERR                0x00000008u
#define PID_STATUS_FIRST_SHIFT         4u
#define PID_STATUS_FIRST               0x00000070u
#define PID_STATUS_SAT_SHIFT           8u
#define PID_STATUS_SAT                 0x00000700u
#define PID_STATUS_AWF_SHIFT           12u
#define PID_STATUS_AWF                 0x00007000u
#define PID_STATUS_OVF_SHIFT           16u
#define PID_STATUS_OVF                 0x00070000u
#define PID_STATUS_CFG_ERR_SHIFT       20u
#define PID_STATUS_CFG_ERR             0x00700000u
#define PID_EXT_CTRL_BANK_SHIFT        0u
#define PID_EXT_CTRL_BANK              0x00000001u
#define PID_EXT_CTRL_SHADOW_EN_SHIFT   1u
#define PID_EXT_CTRL_SHADOW_EN         0x00000002u
#define PID_EXT_CTRL_COMMIT_SHIFT      2u
#define PID_EXT_CTRL_COMMIT            0x00000004u
#define PID_EXT_CTRL_SPW_EN_SHIFT      4u
#define PID_EXT_CTRL_SPW_EN            0x00000070u
#define PID_EXT_CTRL_FF_EN_SHIFT       8u
#define PID_EXT_CTRL_FF_EN             0x00000700u
#define PID_EXT_CTRL_SLEW_EN_SHIFT     12u
#define PID_EXT_CTRL_SLEW_EN           0x00007000u
#define PID_EXT_STATUS_SLW_SHIFT       0u
#define PID_EXT_STATUS_SLW             0x00000007u
#define PID_EXT_STATUS_PEND_SHIFT      4u
#define PID_EXT_STATUS_PEND            0x00000010u
#define PID_CTRL_CH_EN_ALL             0x00000070u
#define PID_CTRL_AW_EN_ALL             0x00000700u
#define PID_CTRL_D_SRC_ALL             0x00007000u

/* Truy cập */
#define PID_R32(off)         (*(volatile uint32_t *)(PID_BASE_ADDR + (off)))
#define PID_RS32(off)        (*(volatile int32_t  *)(PID_BASE_ADDR + (off)))
#define PID_CH_ADDR(k, off)  (PID_CH_STRIDE * ((k) + 1u) + (off))
#define PID_CTRL             PID_R32(PID_OFF_CTRL)
#define PID_STATUS           PID_R32(PID_OFF_STATUS)
#define PID_CYCLE_LAST       PID_R32(PID_OFF_CYCLE_LAST)
#define PID_ID               PID_R32(PID_OFF_ID)
#define PID_EXT_CTRL         PID_R32(PID_OFF_EXT_CTRL)
#define PID_EXT_STATUS       PID_R32(PID_OFF_EXT_STATUS)
#define PID_FF(k)            PID_RS32(PID_OFF_FF0 + 4u * (k))
#define PID_KP(k)             PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_KP))
#define PID_KI_TS(k)          PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_KI_TS))
#define PID_KD_A(k)           PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_KD_A))
#define PID_KD_B(k)           PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_KD_B))
#define PID_OUT_MAX(k)        PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_OUT_MAX))
#define PID_OUT_MIN(k)        PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_OUT_MIN))
#define PID_I_MAX(k)          PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_I_MAX))
#define PID_I_MIN(k)          PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_I_MIN))
#define PID_SP(k)             PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_SP))
#define PID_MEAS(k)           PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_MEAS))
#define PID_OUT(k)            PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_OUT))
#define PID_I_STATE(k)        PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_I_STATE))
#define PID_D_STATE(k)        PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_D_STATE))
#define PID_Y_PREV(k)         PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_Y_PREV))
#define PID_P_DBG(k)          PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_P_DBG))
#define PID_E_PREV(k)         PID_RS32(PID_CH_ADDR((k), PID_CH_OFF_E_PREV))
/* bank 1: chỉ đúng khi EXT_CTRL.BANK = 1 */
#define PID_BETA(k)           PID_RS32(PID_CH_ADDR((k), PID_CHX_OFF_BETA))
#define PID_SLEW_R(k)         PID_RS32(PID_CH_ADDR((k), PID_CHX_OFF_SLEW_R))
#define PID_U_PREV(k)         PID_RS32(PID_CH_ADDR((k), PID_CHX_OFF_U_PREV))

#endif /* PID_REGS_H */
