# SPEC P2v2 — phương án 2 ALU (13 chu kỳ/kênh)

Tác giả: Opus (Architect). Người thực thi: Antigravity CLI (`agy`). Ngày: 2026-11-24. Lần thử: 1/3.
Bối cảnh: RTL PID v1.1 đã PASS (P1b, commit 7c8ecf5): `pid_core.v` lịch cố định 14 bước, 1 q_mul 2 tầng, 1 ALU
(`sat_addsub`), 1 CMP, prefetch toán hạng. Đây là MỘT PHƯƠNG ÁN ĐO ĐẠC (P2), chạy song song với phương án khác; chỉ
phương án tốt nhất được merge. Hành vi (giá trị, cờ, MMIO) KHÔNG đổi — chỉ thêm 1 ALU và đổi lịch.

## 1. Files được phép sửa
- `rtl/pid/pid_core.v`
- `.ai_workspace/worker_report.md` (BẮT BUỘC; dán NGUYÊN VĂN các dòng RESULT / [PASS] / [FAIL] và dòng tổng kết)

## 1b. Files CẤM sửa
- Mọi file khác (`rtl/pid/q_mul.v`, `sat_addsub.v`, `clamp_cmp.v`, `pid_mmio.v`, `pid_regs.vh`, `tb/`, `model/`, `sw/`,
  `docs/`, `scripts/`, `asic/`, `report/`, `results/`, `.claude/`, `CLAUDE.md`, `progress.txt`, `.ai_workspace/spec*.md`).

## 2. `pid_core.v`: tham số `N_ALU` (1 mặc định = lịch v1.1 hiện tại, 2 = lịch dưới)
N_ALU = 2: thêm một instance `sat_addsub` thứ hai (ALU1) với mux toán hạng riêng; lịch 13 bước (S_LAST = 12; đã tính
bằng `model/pid_arch.py` với `Arch(n_alu=2)`; MUL dùng được 2 chu kỳ sau khi phát):
```
s0  ALU0 e       ALU1 s_lo    MUL rw          s7  ALU0 v
s1  ALU0 dy      ALU1 s_hi    MUL t_da        s8  CMP frz
s2  ALU0 e_p                  MUL t_db        s9  CMP I_new
s3                            MUL P           s10 ALU0 u_sum
s4  ALU0 D                    MUL t_i         s11 CMP u_c
s5  ALU0 pd                                   s12 CMP u   -> commit
s6  ALU0 I_c     ALU1 pdf
```
Cờ OVF của ALU1 tính như cờ của chính phép đó ở lịch 1 ALU (s_lo / s_hi chỉ khi SLEW_EN ∧ ¬FIRST; pdf chỉ khi FF_EN).
Giữ `// @op` cho lịch mặc định (N_ALU = 1) đúng như hiện tại; lịch N_ALU = 2 viết bằng nhánh `generate`/case riêng, chú
thích `// @op2 ...`. Prefetch, commit, cờ: như hiện tại. N_ALU = 1 không được sinh ALU thứ hai.

## 3. Quy tắc mã
Như spec P1b mục 4. Mặc định (không override tham số) phải cho RTL hoạt động y hệt commit 7c8ecf5.

## 4. Nghiệm thu (worker tự chạy, đúng nguyên văn, từ `tb/` trừ mục 2)
Để thử N_ALU = 2 mà không sửa tb: tạm đổi giá trị MẶC ĐỊNH của tham số thành 2, chạy 1, rồi trả về 1 và chạy lại 1
(dán cả hai lần vào báo cáo). Bản nộp cuối: mặc định = 1.
1. `vsim -c -do "set LIB w_ag2; set CPC 13; do run_pid.do"` (khi mặc định = 2) / `vsim -c -do "set LIB w_ag2; do run_pid.do"` (khi = 1) -> 2 dòng `[PASS]`.
2. `bash scripts/fast_regress.sh --strict pid_core.v --lib w_fast2` (từ gốc repo, mặc định = 1) -> `[PASS] fast_regress`.
3. KHÔNG chạy Quartus, KHÔNG chạy OpenLane.

## Phản hồi lỗi cũ
(trống)
