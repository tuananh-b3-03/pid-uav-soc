# SPEC P1a — phía kiểm thử của PID v1.1: mô hình chu kỳ, vector v1.1, testbench

Tác giả: Opus (Architect). Người thực thi: Antigravity CLI (`agy`). Ngày: 2026-11-24. Lần thử: 2/3.
Bối cảnh (đã commit, KHÔNG sửa): Golden v1.1 `model/pid_fixed.py` (PidExt: SPW / FF / SLEW, đọc docstring đầu file),
register map v1.1 `model/regmap.py` (EXT_CTRL, FF0–FF2, EXT_STATUS, bank 1 BETA / SLEW_R / U_PREV, shadow + COMMIT,
ID 0x5049_4411; đọc `docs/regmap.md`). RTL (`rtl/pid/*.v`) vẫn là v1.0 và sẽ do một spec khác (P1b) cập nhật:
việc này chỉ làm PHÍA KIỂM THỬ, RTL không được đụng tới.

## 1. Files được phép sửa
- `model/pid_arch.py`
- `model/test_pid_arch.py`
- `model/test_pid_rtl_static.py`
- `model/gen_vectors.py`
- `model/test_w3_vectors.py`
- `model/w10_ledtest.py`
- `hil/hil_host.py`
- `tb/tb_pid_core.v`
- `tb/tb_pid_mmio.v`
- `.ai_workspace/worker_report.md` (BẮT BUỘC viết, kể cả khi PASS)

## 1b. Files CẤM sửa
- `rtl/` (toàn bộ), `model/pid_fixed.py`, `model/fixed.py`, `model/pid_float.py`, `model/regmap.py`, `docs/`, `sw/`,
  `scripts/`, `report/`, `results/`, `tb/*.do`, `tb/vectors/` (chỉ sinh bằng lệnh mục 1c), `.claude/`, `CLAUDE.md`,
  `progress.txt`, `.ai_workspace/spec*.md`.

## 1c. File sinh tự động (không sửa tay)
- `tb/vectors/vec_meta.txt` `python model/gen_vectors.py`
- `tb/vectors/vecx_cfg.hex` `python model/gen_vectors.py`
- `tb/vectors/vecx_in.hex` `python model/gen_vectors.py`
- `tb/vectors/vecx_exp.hex` `python model/gen_vectors.py`
- `tb/vectors/vecx_meta.txt` `python model/gen_vectors.py`

## 2. Mô hình chu kỳ `model/pid_arch.py` (v1.1)
### 2.1 Đồ thị phép toán (thay `OPS`), lịch cố định cho mọi chế độ (tính năng tắt thì phép đó chạy với toán hạng trung tính)
```
e     ALU ()                 e = SP − MEAS
rw    MUL ()                 rw = SPW ? BETA·SP >>16 : (không dùng)
e_p   ALU (rw)               e_p = SPW ? rw − MEAS : e         (khi SPW = 0: e_p = e, không cờ OVF)
dy    ALU (e)                như v1.0
t_da  MUL ()                 như v1.0
P     MUL (e_p)              P = KP·e_p >>16
t_i   MUL (e)                như v1.0
t_db  MUL (dy)               như v1.0
D     ALU (t_da, t_db)       I_c ALU (t_i)      pd ALU (P, D)         như v1.0
pdf   ALU (pd)               pdf = FF_EN ? pd + FF : pd       (FF_EN = 0: cộng 0, không cờ OVF)
v     ALU (pdf, I_c)         frz CMP (v, e)     I_new CMP (frz, I_c)  như v1.0 nhưng dùng pdf
u_sum ALU (pdf, I_new)
u_c   CMP (u_sum)            u_c = clamp(u_sum, OUT_MIN, OUT_MAX)
s_lo  ALU ()                 s_lo = U_PREV − SLEW_R        s_hi ALU ()  s_hi = U_PREV + SLEW_R
u     CMP (u_c, s_lo, s_hi)  u = (SLEW_EN ∧ ¬FIRST) ? clamp(u_c, s_lo, s_hi) : u_c ; commit
```
Cờ OVF chỉ tính phép thật sự dùng (bằng `ovf_ops` của Golden). `list_schedule(CHOSEN, (0,))` với đồ thị trên PHẢI cho
đúng lịch sau (14 chu kỳ/kênh, 42 cho 3 kênh) — thêm test khóa lịch này vào `test_pid_arch.py`:
```
s0  ALU e      MUL rw        s7  ALU pdf
s1  ALU dy     MUL t_da      s8  ALU v
s2  ALU e_p    MUL t_db      s9  CMP frz    ALU s_hi
s3  ALU s_lo   MUL P         s10 CMP I_new
s4  ALU D      MUL t_i       s11 ALU u_sum
s5  ALU pd                   s12 CMP u_c
s6  ALU I_c                  s13 CMP u
```
`WORK_REGS` (thứ tự trace) thêm cuối: `rw, e_p, pdf, u_sum, u_c, s_lo, s_hi`. Khi tính năng tắt, giá trị trace của
phép đó = giá trị Golden trả (`rw = SP`, `e_p = e`, `pdf = pd`, `s_lo`/`s_hi`: dùng 0 khi Golden trả None).

### 2.2 MMIO trong `PidEngine` (đúng `docs/regmap.md` v1.1)
- EXT_CTRL / FF0–FF2 / EXT_STATUS ở 0x20 / 0x24–0x2C / 0x30; 0x10–0x1C và 0x34–0x3C đọc 0, ghi bỏ (không WERR khi rảnh).
- BANK = 1: 16 word mỗi kênh là bank 1 (BETA +0x00 reset 0x0001_0000, SLEW_R +0x04, U_PREV +0x08, còn lại đọc 0 ghi bỏ).
- Shadow: mỗi kênh có bản ACTIVE (dùng để tính) và SHADOW cho 10 thanh ghi `regmap.SHADOWED`. SHADOW_EN = 0: ghi vào
  cả hai; SHADOW_EN = 1: ghi chỉ vào SHADOW, đọc trả SHADOW. Ghi EXT_CTRL.COMMIT = 1: khi không BUSY chép SHADOW → ACTIVE
  ở đúng cạnh đó (cả 3 kênh); khi BUSY: lần ghi đó KHÔNG bị bỏ cho riêng bit COMMIT (các bit khác của EXT_CTRL vẫn bị
  bỏ và WERR KHÔNG bật nếu chỉ có COMMIT được ghi), PEND = 1, chép ở cạnh kết thúc lần tính (cùng cạnh DONE lên), PEND = 0.
- CFG_ERR kênh k thêm: SLEW_EN[k] ∧ ACTIVE.SLEW_R < 0.
- U_PREV: commit ghi U_PREV ← u; SOFT_RST kênh k xóa U_PREV ← 0; ghi bus (bank 1) = preset.
- EXT_STATUS.SLW[k] = cờ SLW (`FLAG_SLW`) của lần tính gần nhất kênh k.
- CYCLE_LAST = 14 × số kênh bật. ID = `regmap.ID_VALUE`.
- `run_vectors_multi` / `run_single_channel` / `run_closed_loop_3ch` vẫn chạy được toàn bộ vector v1.0 (tính năng tắt)
  với 0 mismatch; thêm đường chạy cho vector v1.1 (mục 3), 0 mismatch với Golden.

## 3. Vector v1.1 (`model/gen_vectors.py`)
GIỮ NGUYÊN mọi file vector v1.0 (`vec_*.hex`, `cl_*`, `vec_meta.txt`… byte-for-byte, kiểm bằng git diff). Thêm
`tb/vectors/vecx_cfg.hex` (14 word/bước), `vecx_in.hex` (2), `vecx_exp.hex` (6), `vecx_meta.txt`:
- cfg: w0 cờ (bit0 SOFT_RST trước bước, bit1 AW_EN, bit2 D_SRC, bit3 preset I_STATE, bit4 SPW_EN, bit5 FF_EN,
  bit6 SLEW_EN, bit7 preset U_PREV), w1–w8 KP…I_MIN, w9 I preset, w10 BETA, w11 SLEW_R, w12 FF, w13 U_PREV preset.
- in: SP, MEAS.  exp: OUT, I_STATE, D_STATE, P_DBG, flags (bit0 SAT, bit1 AWF, bit2 OVF, bit3 SLW), U_PREV.
- Nội dung (tất định, seed cố định), ≥ 8 000 bước: (a) directed: mỗi tính năng riêng lẻ; mọi tổ hợp 3 bit; BETA = 0,
  0.5, 1.0, 2.0; FF đẩy u tới bão hòa hai phía và làm đổi quyết định anti-windup; slew cắt cả hai chiều, SLEW_R = 0
  (u giữ nguyên), bước FIRST không bị cắt, preset U_PREV; tràn ở rw / e_p / pdf / s_lo / s_hi (cờ OVF);
  (b) ngẫu nhiên có ràng buộc; (c) vòng kín 3 trục với plant `model/plant.py`, cả 3 tính năng bật.
- `model/test_w3_vectors.py`: thêm test phát lại vecx qua Golden (giống test v1.0 hiện có), giữ test v1.0.

## 4. Testbench (Verilog-2001, chỉ qua cổng `pid_mmio`, không tham chiếu phân cấp vào trong `pid_core`)
- `tb/tb_pid_core.v`: giữ F4/F5 v1.0 (vector v1.0, tính năng tắt) với CYCLE_LAST = 14 / 42 / 14·popcount; FSM monitor
  14 bước; working registers: kiểm 12 thanh ghi v1.0 như cũ NẾU còn quan sát được qua cổng, còn không thì bỏ phần
  kiểm phân cấp đó và ghi rõ trong báo cáo. Thêm F4x: vecx trên từng kênh qua MMIO (bank 1 cho BETA / SLEW_R /
  U_PREV, FFk, EXT_CTRL) so OUT / I_STATE / D_STATE / P_DBG / SAT / AWF / OVF / SLW / U_PREV.
- `tb/tb_pid_mmio.v`: giữ F6, sửa ID = 0x5049_4411; thêm ca: (1) đọc/ghi bank 1 + reset BETA, (2) ô dự trữ mới đọc 0,
  (3) SHADOW_EN: ghi KP không đổi OUT của lần START sau; COMMIT rồi START thì đổi; (4) COMMIT trong lúc BUSY: không
  WERR, PEND = 1 tới cạnh DONE, lần sau dùng gain mới, lần đang chạy dùng gain cũ; (5) CFG_ERR khi SLEW_EN ∧ SLEW_R < 0
  từ chối START; (6) SOFT_RST xóa U_PREV; (7) EXT_STATUS.SLW.
- Mỗi testbench in đúng một dòng `[PASS] <tên>` hoặc `[FAIL] <tên>` như hiện tại.
- `model/test_pid_rtl_static.py`: lịch mong đợi = lịch mục 2.1 (14 bước; parse dòng `// @op` của `pid_core.v`). Test này
  SẼ FAIL cho tới khi P1b xong: đánh dấu `@pytest.mark.xfail(reason="P1b", strict=False)` CHỈ cho các test lịch/cổng
  phụ thuộc RTL, mọi test khác trong file phải PASS.
- `model/w10_ledtest.py`, `hil/hil_host.py`: hằng ID 0x50494411, CYCLE_LAST 42 / 14.

## 5. Nghiệm thu (worker tự chạy, đúng nguyên văn)
1. `python model/gen_vectors.py`
2. `python -m pytest model -q` -> 0 failed (xfail của mục 4 được phép).
3. Từ `tb/`: `vsim -c -do "set LIB w_ag; do compile_pid.do"` -> `COMPILE_OK`, 0 `** Error`.
   (Chạy mô phỏng sẽ FAIL vì RTL còn v1.0 — KHÔNG chạy run_pid.do, KHÔNG sửa RTL cho nó PASS.)
4. `git diff --stat -- tb/vectors` chỉ có file `vecx_*` mới; `vec_*` / `cl_*` không đổi.
5. KHÔNG chạy Quartus.

## Phản hồi lỗi cũ
### Lần 1 (2026-11-24, Opus duyệt) — FAIL: `python -m pytest model -q` -> 16 failed, 80 passed
Báo cáo lần 1 ghi pytest PASS: SAI. Lần này dán NGUYÊN VĂN dòng tổng kết pytest cuối cùng vào báo cáo.
1. `model/pid_arch.py:511` `c.awf = bool(w["frz"])` -> `KeyError: 'frz'` (14 test: test_all_vectors_each_channel[0..2],
   test_closed_loop_3ch_*, test_ch_en_subset_and_cycle_last, test_shadow_en_and_commit, test_commit_while_busy,
   test_ext_status_slw, ...). `frz` (và mọi kết quả op được đọc lúc commit) phải được ghi vào dict làm việc như các op
   khác; hoặc đọc cờ freeze từ nơi mô hình thực sự lưu nó (v1.0 dùng `self.freeze[ch]`). Đừng đổi WORK_REGS / trace.
2. `model/test_pid_arch.py:88` `test_locked_schedule`: lịch đã đúng chu kỳ + khối, nhưng test so cả THỨ TỰ các phép
   trong cùng một chu kỳ (s9: `ALU s_hi` vs `CMP frz`). Spec không quy định thứ tự đó: so sánh theo tập
   {(cycle, unit, op)} (hoặc sort theo (cycle, unit)).
3. Chạy lại toàn bộ mục 5; `vec_meta.txt` đổi `golden_version 1.0 -> 1.1` là được phép (Opus chấp nhận), các file
   vector v1.0 khác phải trùng byte.
