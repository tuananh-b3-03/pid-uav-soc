# SPEC P1b — RTL PID v1.1: `pid_core.v` + `pid_mmio.v`

Tác giả: Opus (Architect). Người thực thi: Antigravity CLI (`agy`). Ngày: 2026-11-24. Lần thử: 2/3.
Đã khóa (commit trên nhánh chính, KHÔNG sửa): Golden v1.1 `model/pid_fixed.py` (đọc docstring đầu file), register map
v1.1 `model/regmap.py` → `rtl/pid/pid_regs.vh` (sinh sẵn, dùng macro của nó), `docs/regmap.md` (ngữ nghĩa từng thanh
ghi/bit, ĐỌC KỸ), mô hình chu kỳ `model/pid_arch.py` (chuẩn cho hành vi MMIO từng chu kỳ: shadow, COMMIT, PEND, bank),
testbench `tb/tb_pid_core.v`, `tb/tb_pid_mmio.v`, vector `tb/vectors/vec*_*.hex`, `model/test_pid_rtl_static.py`.
RTL hiện tại = v1.0 + prefetch toán hạng (P2a, commit c022430): GIỮ prefetch và mở rộng nó.

## 1. Files được phép sửa
- `rtl/pid/pid_core.v`
- `rtl/pid/pid_mmio.v`
- `.ai_workspace/worker_report.md` (BẮT BUỘC; dán NGUYÊN VĂN các dòng RESULT / [PASS] / [FAIL] và dòng tổng kết pytest)

## 1b. Files CẤM sửa
- Mọi file khác: `rtl/pid/q_mul.v`, `sat_addsub.v`, `clamp_cmp.v`, `pid_regs.vh`, `tb/`, `model/`, `sw/`, `docs/`,
  `scripts/`, `report/`, `results/`, `asic/`, `.claude/`, `CLAUDE.md`, `progress.txt`, `.ai_workspace/spec*.md`.
  Nếu testbench/mô hình có vẻ sai so với spec: ghi vào báo cáo và DỪNG, không sửa.

## 2. Datapath `pid_core` (1 q_mul 2 tầng, 1 sat_addsub, 1 clamp_cmp — KHÔNG thêm khối tính toán)
Lịch cố định 14 bước/kênh (S_LAST = 13), mọi chế độ chạy đủ 14 bước. MUL: kết quả dùng được 2 chu kỳ sau khi phát
(đọc qua bypass `q_y` ở đúng chu kỳ đó, hoặc từ thanh ghi w_* sau đó). Mỗi dòng op giữ chú thích `// @op <s> <UNIT> <op>`
đúng như v1.0 (test_pid_rtl_static.py parse chúng):
```
s0  ALU e    = SP − MEAS                      MUL rw   = BETA·SP >>16           (mọi chế độ)
s1  ALU dy   (như v1.0)                       MUL t_da = KD_A·D_STATE >>31
s2  ALU e_p  = SPW ? rw − MEAS : e            MUL t_db = KD_B·dy >>16
s3  ALU s_lo = U_PREV − SLEW_R                MUL P    = KP·e_p >>16
s4  ALU D    = t_da − t_db                    MUL t_i  = KI_TS·e >>31
s5  ALU pd   = P + D
s6  ALU I_c  = I_STATE + t_i
s7  ALU pdf  = pd + (FF_EN ? FF : 0)
s8  ALU v    = pdf + I_c
s9  CMP frz  (như v1.0, dùng v)               ALU s_hi = U_PREV + SLEW_R
s10 CMP I_new (như v1.0)
s11 ALU u_sum = pdf + I_new
s12 CMP u_c  = clamp(u_sum, OUT_MIN, OUT_MAX)
s13 CMP u    = (SLEW_EN ∧ ¬FIRST) ? clamp(u_c, s_lo, s_hi) : u_c        -> commit
```
- SPW = 0: e_p = e (mux, không phải phép trừ), rw bỏ qua. FF_EN = 0: cộng 0. Khi tắt cả 3 tính năng, mọi kết quả
  và cờ phải trùng v1.0 (vector v1.0 chạy trên RTL v1.1).
- OVF: OR các cờ tràn của đúng những phép mà Golden đếm (`ovf_ops`): rw và e_p chỉ khi SPW; pdf chỉ khi FF_EN; s_lo /
  s_hi chỉ khi SLEW_EN ∧ ¬FIRST; dy như v1.0 (không khi FIRST); u_sum luôn.
- SAT = (u_c ≠ u_sum); SLW = (u ≠ u_c); AWF = frz. Commit thêm `c_slw`, và U_PREV ← u.
- Prefetch (P2a): nạp thêm BETA, SLEW_R (bản ACTIVE), U_PREV, FFk của kênh sắp chạy cùng cạnh với 14 word hiện có;
  `srst` (SOFT_RST cùng lần ghi START) cũng xóa U_PREV đọc vào (→ 0). Bit spw/ff/slew của kênh đọc theo `ch` (nhỏ).

## 3. `pid_mmio` (đúng `docs/regmap.md` v1.1, hành vi từng chu kỳ = `model/pid_arch.py`)
- Cửa sổ 8 bit địa chỉ, không đổi. ID = `PID_ID_VALUE`. Khối chung thêm EXT_CTRL (0x20), FF0–FF2 (0x24–0x2C),
  EXT_STATUS (0x30); 0x10–0x1C, 0x34–0x3C đọc 0 ghi bỏ.
- BANK: EXT_CTRL.BANK = 1 → 16 word mỗi kênh là bank 1 (BETA reset `PID_BETA_RESET`, SLEW_R, U_PREV; word khác đọc 0
  ghi bỏ). U_PREV ghi được (preset), commit ghi U_PREV ← u, SOFT_RST xóa U_PREV.
- Shadow: tham số `parameter SHADOW = 1`. SHADOW = 1: mỗi kênh có bản ACTIVE (pid_core dùng) và SHADOW cho các word
  `PID_CH_SHADOW_MASK` (bank 0) / `PID_CHX_SHADOW_MASK` (bank 1). SHADOW_EN = 0: ghi vào cả hai; SHADOW_EN = 1: ghi
  chỉ vào SHADOW, đọc trả SHADOW. COMMIT khi không BUSY: chép ở chính cạnh đó; khi BUSY: chỉ bit COMMIT được nhận
  (không WERR nếu lần ghi đó chỉ có COMMIT — đúng như pid_arch.py), PEND = 1, chép ở cạnh DONE lên, PEND = 0.
  SHADOW = 0 (biến thể diện tích nhỏ cho ASIC P2): không có bản SHADOW, SHADOW_EN đọc 0, COMMIT không làm gì, PEND = 0.
- CFG_ERR[k] thêm SLEW_EN[k] ∧ ACTIVE.SLEW_R[k] < 0. EXT_STATUS.SLW[k] từ commit.
- CYCLE_LAST = 14 × số kênh bật (từ lịch, không hằng số tay).

## 4. Quy tắc mã
Verilog-2001; không latch (mọi `always @(*)` gán mặc định trước), FSM tách datapath; thanh ghi điều khiển reset bất
đồng bộ `rst_n` mức thấp; thanh ghi dữ liệu không reset chỉ khi luôn được ghi trước khi đọc (như w_* / prefetch hiện tại);
không `initial`, không `#delay`, không pragma lint_off; `default_nettype none` giữ nguyên. Khai báo mọi wire TRƯỚC khi
dùng trong kết nối cổng (lỗi vlog-2388 nếu dùng trước khai báo).

## 5. Nghiệm thu (worker tự chạy, đúng nguyên văn)
1. Từ `tb/`: `vsim -c -do "set LIB w_ag; do run_pid.do"` -> `[PASS] tb_pid_mmio` và `[PASS] tb_pid_core`, 0 `** Error`.
   (tb_pid_core chạy cả vector v1.0 và vecx v1.1; có thể mất 10–20 phút.)
2. Từ `tb/`: `vsim -c -do "set LIB w_ag; do run_unit.do"` -> 3 dòng `[PASS]`.
3. `python -m pytest model -q` -> 0 failed. Các test `xfail(reason="P1b")` trong `model/test_pid_rtl_static.py` lúc này
   phải PASS (hiện là XPASS / PASS) — nếu test nào vẫn fail, ghi rõ trong báo cáo.
4. `bash scripts/fast_regress.sh --strict pid_core.v,pid_mmio.v` -> `[PASS] fast_regress` (lint Verilator strict).
5. KHÔNG chạy Quartus, KHÔNG chạy OpenLane.

## Phản hồi lỗi cũ
### Lần 1 (2026-11-24, Opus duyệt) — chức năng ĐẠT, chỉ còn lint
Sau khi Opus sửa 5 lỗi testbench (4 do bạn chỉ ra — cảm ơn, phân tích đúng): `run_pid` PASS (F4 37 713, F5 2 400,
F4x 25 401, 7 mask, 15 ca MMIO: 0 lỗi), `run_unit` 3/3, pytest 96 passed. KHÔNG đổi hành vi nữa.
Việc lần 2 (CHỈ dọn lint, không đổi chức năng): `bash scripts/fast_regress.sh --strict pid_core.v,pid_mmio.v` FAIL vì
WIDTHEXPAND trong pid_core.v / pid_mmio.v:
- `pid_core.v:129–142`, `pid_mmio.v:255–258`: `({x, 4'd0} + \`PID_CW_*) * 32` — cộng 6 bit với hằng 4 bit; viết chỉ số
  đúng độ rộng (ví dụ `{x, 4'd0} + {2'b00, \`PID_CW_KP}` hoặc localparam integer) — giá trị chỉ số không được đổi.
- `pid_mmio.v:180, 236`: `gword` (4 bit) == `\`PID_W_*` (6 bit) — so sánh cùng độ rộng.
- Mọi cảnh báo strict khác trong 2 file (trừ UNUSED*, DECLFILENAME, GENUNNAMED, PINCONNECTEMPTY).
Nghiệm thu lần 2: mục 5 đầy đủ; `fast_regress --strict` phải `[PASS] fast_regress`, và `run_pid` vẫn PASS y như trên.
