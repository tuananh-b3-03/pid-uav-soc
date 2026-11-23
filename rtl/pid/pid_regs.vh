// pid_regs.vh — SINH TỰ ĐỘNG bởi model/regmap.py — không sửa tay; sửa regmap.py rồi chạy lại.
// Register map PID Engine, xem docs/regmap.md.
`ifndef PID_REGS_VH
`define PID_REGS_VH

`define PID_ID_VALUE        32'h50494411
`define PID_N_CH            3

// Word index trong cửa sổ (addr[7:2]); khối chung
`define PID_W_CTRL           6'd0
`define PID_W_STATUS         6'd1
`define PID_W_CYCLE_LAST     6'd2
`define PID_W_ID             6'd3
`define PID_W_EXT_CTRL       6'd8
`define PID_W_FF0            6'd9
`define PID_W_FF1            6'd10
`define PID_W_FF2            6'd11
`define PID_W_EXT_STATUS     6'd12

// Word index trong một kênh (addr[5:2]); kênh = addr[7:6] - 1
`define PID_CW_KP            4'd0
`define PID_CW_KI_TS         4'd1
`define PID_CW_KD_A          4'd2
`define PID_CW_KD_B          4'd3
`define PID_CW_OUT_MAX       4'd4
`define PID_CW_OUT_MIN       4'd5
`define PID_CW_I_MAX         4'd6
`define PID_CW_I_MIN         4'd7
`define PID_CW_SP            4'd8
`define PID_CW_MEAS          4'd9
`define PID_CW_OUT           4'd10
`define PID_CW_I_STATE       4'd11
`define PID_CW_D_STATE       4'd12
`define PID_CW_Y_PREV        4'd13
`define PID_CW_P_DBG         4'd14
`define PID_CW_E_PREV        4'd15

// v1.1: word index trong một kênh, bank 1 (EXT_CTRL.BANK = 1)
`define PID_CXW_BETA         4'd0
`define PID_CXW_SLEW_R       4'd1
`define PID_CXW_U_PREV       4'd2
`define PID_BETA_RESET      32'h00010000

// Bit field: <REG>_<FIELD> = vị trí LSB, <REG>_<FIELD>_W = độ rộng
`define PID_CTRL_START        0
`define PID_CTRL_START_W      1
`define PID_CTRL_SOFT_RST     1
`define PID_CTRL_SOFT_RST_W   1
`define PID_CTRL_CH_EN        4
`define PID_CTRL_CH_EN_W      3
`define PID_CTRL_AW_EN        8
`define PID_CTRL_AW_EN_W      3
`define PID_CTRL_D_SRC        12
`define PID_CTRL_D_SRC_W      3
`define PID_STATUS_BUSY         0
`define PID_STATUS_BUSY_W       1
`define PID_STATUS_DONE         1
`define PID_STATUS_DONE_W       1
`define PID_STATUS_START_ERR    2
`define PID_STATUS_START_ERR_W  1
`define PID_STATUS_WERR         3
`define PID_STATUS_WERR_W       1
`define PID_STATUS_FIRST        4
`define PID_STATUS_FIRST_W      3
`define PID_STATUS_SAT          8
`define PID_STATUS_SAT_W        3
`define PID_STATUS_AWF          12
`define PID_STATUS_AWF_W        3
`define PID_STATUS_OVF          16
`define PID_STATUS_OVF_W        3
`define PID_STATUS_CFG_ERR      20
`define PID_STATUS_CFG_ERR_W    3
`define PID_EXT_CTRL_BANK         0
`define PID_EXT_CTRL_BANK_W       1
`define PID_EXT_CTRL_SHADOW_EN    1
`define PID_EXT_CTRL_SHADOW_EN_W  1
`define PID_EXT_CTRL_COMMIT       2
`define PID_EXT_CTRL_COMMIT_W     1
`define PID_EXT_CTRL_SPW_EN       4
`define PID_EXT_CTRL_SPW_EN_W     3
`define PID_EXT_CTRL_FF_EN        8
`define PID_EXT_CTRL_FF_EN_W      3
`define PID_EXT_CTRL_SLEW_EN      12
`define PID_EXT_CTRL_SLEW_EN_W    3
`define PID_EXT_STATUS_SLW          0
`define PID_EXT_STATUS_SLW_W        3
`define PID_EXT_STATUS_PEND         4
`define PID_EXT_STATUS_PEND_W       1

// Bit i = 1: thanh ghi kênh có word index i là RW (ghi được từ bus khi không BUSY)
`define PID_CH_RW_MASK     16'h0BFF
`define PID_STATUS_RESET    32'h00000070
`define PID_CTRL_RESET      32'h00007770
// v1.1: bit i = 1: word i của kênh (bank 0 / bank 1) thuộc bộ shadow + COMMIT
`define PID_CH_SHADOW_MASK  16'h00FF
`define PID_CHX_SHADOW_MASK 16'h0003

`endif
