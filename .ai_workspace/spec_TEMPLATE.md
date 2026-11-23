# SPEC <X> — <tên việc>

Tác giả: Opus (Architect). Người thực thi: Antigravity CLI (`agy`). Ngày: <YYYY-MM-DD>. Lần thử: 1/3.
Bối cảnh: <đã PASS gì, không sửa gì>. Testbench đã khóa (Opus): `tb/<tb_x>.v`, `tb/run_<x>.do`.

## 1. Files được phép sửa
- `rtl/pid/<file>.v`
- `.ai_workspace/worker_report.md` (BẮT BUỘC viết, kể cả khi PASS)

## 1b. Files CẤM sửa
- Mọi file khác (`tb/`, `model/`, `scripts/`, `sw/` trừ mục 1, `docs/`, `report/`, `results/`, `.claude/`, `CLAUDE.md`,
  `progress.txt`, `.ai_workspace/spec*.md`).

## 1c. File sinh tự động (không sửa tay) — dòng: `file` `lệnh sinh --check`
<!-- - `sw/pid_regs.h` `python model/regmap.py --check` -->

## 2. Giao diện
Port / thanh ghi (offset căn 4 byte, từ `model/regmap.py`), định dạng bit (Q16.16 / Q1.31), reset value.

## 3. Hành vi
FSM (trạng thái, chuyển trạng thái), lịch chu kỳ (khớp `model/pid_arch.py`), thứ tự phép toán a–d, tràn / bão hòa.

## 4. Quy tắc mã
Verilog-2001 (hoặc C99 RV32I: không malloc/printf/float, nhân-chia biến). Không latch, không pragma lint_off.

## 5. Nghiệm thu (worker tự chạy, đúng nguyên văn)
1. Từ `tb/`: `vsim -c -do "set LIB w_ag; do run_<x>.do"` -> <n> dòng `[PASS]`, 0 `** Error`.
2. KHÔNG chạy Quartus.

## Phản hồi lỗi cũ
<!-- Opus ghi: lần thử, file:line, quy tắc, kết quả mong đợi -->
