# SPEC P2v1 — phương án bộ nhân 3 tầng pipeline (tăng Fmax), 15 chu kỳ/kênh

Tác giả: Opus (Architect). Người thực thi: Antigravity CLI (`agy`). Ngày: 2026-11-24. Lần thử: 1/3.
Bối cảnh: RTL PID v1.1 đã PASS (P1b, commit 7c8ecf5): `pid_core.v` lịch cố định 14 bước, 1 q_mul 2 tầng, 1 ALU, 1 CMP,
prefetch toán hạng. Đây là MỘT PHƯƠNG ÁN ĐO ĐẠC (P2): chạy song song với phương án khác trên worktree khác; chỉ
phương án tốt nhất được merge. Hành vi (giá trị, cờ, MMIO) KHÔNG đổi — chỉ đổi độ trễ bộ nhân và lịch.

## 1. Files được phép sửa
- `rtl/pid/q_mul.v`
- `rtl/pid/pid_core.v`
- `.ai_workspace/worker_report.md` (BẮT BUỘC; dán NGUYÊN VĂN các dòng RESULT / [PASS] / [FAIL] và dòng tổng kết)

## 1b. Files CẤM sửa
- Mọi file khác (`rtl/pid/pid_mmio.v`, `sat_addsub.v`, `clamp_cmp.v`, `pid_regs.vh`, `tb/`, `model/`, `sw/`, `docs/`,
  `scripts/`, `asic/`, `report/`, `results/`, `.claude/`, `CLAUDE.md`, `progress.txt`, `.ai_workspace/spec*.md`).

## 2. `q_mul.v`: tham số `STAGES` (2 mặc định = y hệt hiện tại, 3 = phương án này)
- STAGES = 3: kết quả hợp lệ ở chu kỳ c+3 (vẫn 1 lệnh/chu kỳ, không stall, tag/ovf đi cùng). Chia phép nhân 32×32 để
  không còn một bộ nhân 32×32 tổ hợp trong một tầng: tầng 1 tính 2 tích riêng 32×16 có dấu/không dấu (a·b[15:0] không
  dấu theo b, a·b[31:16] có dấu) vào thanh ghi; tầng 2 cộng tích riêng (dịch 16) + hằng làm tròn; tầng 3 dịch, kiểm tràn
  (luật bit như cũ: sh = 16 → r[63:47] đồng nhất; sh = 31 → r[63] == r[62]) và bão hòa. Kết quả PHẢI trùng bit STAGES = 2.
- STAGES = 2: giữ nguyên mạch hiện tại (để FPGA và mặc định không đổi).

## 3. `pid_core.v`: tham số `MUL_LAT` (2 mặc định = lịch v1.1 hiện tại, 3 = lịch dưới), truyền `STAGES(MUL_LAT)` cho q_mul
Lịch MUL_LAT = 3 (15 bước, S_LAST = 14; đã tính bằng `model/pid_arch.py` với `Arch(lat_mul=3)`; kết quả MUL dùng được
3 chu kỳ sau khi phát):
```
s0  ALU e        MUL rw          s8  ALU pdf
s1  ALU dy       MUL t_da        s9  ALU v
s2  ALU s_lo     MUL t_db        s10 CMP frz
s3  ALU e_p      MUL t_i         s11 CMP I_new
s4  ALU s_hi     MUL P           s12 ALU u_sum
s5  ALU D                        s13 CMP u_c
s6  ALU I_c                      s14 CMP u   -> commit
s7  ALU pd
```
Chú ý phụ thuộc: P cần e_p (s3) → phát ở s4; t_i cần e (s0). Giữ `// @op` cho lịch mặc định (MUL_LAT = 2) đúng như hiện
tại (test tĩnh đọc chúng); lịch MUL_LAT = 3 viết bằng nhánh `generate`/case riêng, có chú thích `// @op3 ...` cùng định
dạng. Prefetch, commit, cờ, OVF: như hiện tại. Không thêm khối tính toán.

## 4. Quy tắc mã
Như spec P1b mục 4 (Verilog-2001, không latch, reset bất đồng bộ cho điều khiển, không pragma lint_off, khai báo trước khi
dùng). Mặc định (không override tham số) phải cho RTL hoạt động y hệt commit 7c8ecf5.

## 5. Nghiệm thu (worker tự chạy, đúng nguyên văn, từ `tb/` trừ mục 3–4)
Để thử MUL_LAT = 3 mà không sửa tb: tạm đổi giá trị MẶC ĐỊNH của tham số trong `pid_core.v` thành 3, chạy 1–2, rồi
trả mặc định về 2 và chạy lại 1–2 với giá trị mặc định (dán cả hai lần vào báo cáo). Bản nộp cuối: mặc định = 2.
1. `vsim -c -do "set LIB w_ag; set CPC 15; do run_pid.do"` (khi mặc định = 3) / `vsim -c -do "set LIB w_ag; do run_pid.do"` (khi = 2) -> 2 dòng `[PASS]`.
2. `vsim -c -do "set LIB w_ag; set QLAT 3; do run_unit.do"` (khi q_mul mặc định STAGES = 3) / `vsim -c -do "set LIB w_ag; do run_unit.do"` (= 2) -> 3 dòng `[PASS]`.
3. `bash scripts/fast_regress.sh --strict pid_core.v,q_mul.v` (từ gốc repo, mặc định = 2) -> `[PASS] fast_regress`.
4. KHÔNG chạy Quartus, KHÔNG chạy OpenLane.

## Phản hồi lỗi cũ
(trống)
