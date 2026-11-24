# SPEC P3a — cắt đường găng góc ss: giải mã bước one-hot có thanh ghi trong `pid_core.v`

Tác giả: Opus (Architect). Người thực thi: Antigravity CLI (`agy`). Ngày: 2026-11-24. Lần thử: 1/3.
Bối cảnh: RTL PID v1.1 (commit a46f8e2) PASS chức năng. OpenLane sky130 (clock 20 ns, góc max_ss_100C_1v60) báo
slack −6,7 ns; đường xấu nhất: `u_core.s[3]` (bộ đếm bước) → cây buffer fanout (~5 ns) → giải mã `case (s)` của mux toán
hạng ALU/MUL/CMP → `sat_addsub` → thanh ghi w_*. 1 460 đường vi phạm, gần như tất cả bắt đầu từ `s[*]`.
Mục tiêu: bỏ phần giải mã `s` khỏi đường dữ liệu. KHÔNG đổi hành vi (giá trị, cờ, số chu kỳ = 14/kênh, MMIO).

## 1. Files được phép sửa
- `rtl/pid/pid_core.v`
- `.ai_workspace/worker_report.md` (BẮT BUỘC; dán NGUYÊN VĂN các dòng RESULT / [PASS] / [FAIL] và dòng tổng kết pytest)

## 1b. Files CẤM sửa
- Mọi file khác (`rtl/pid/q_mul.v`, `sat_addsub.v`, `clamp_cmp.v`, `pid_mmio.v`, `pid_regs.vh`, `tb/`, `model/`, `sw/`,
  `docs/`, `scripts/`, `asic/`, `report/`, `results/`, `.claude/`, `CLAUDE.md`, `progress.txt`, `.ai_workspace/spec*.md`).

## 2. Thay đổi
1. Thêm thanh ghi one-hot `reg [13:0] st;` (reset bất đồng bộ về 0) cập nhật CÙNG cạnh với `s`: `start` → `st = 14'd1`;
   `busy` và `s == S_LAST` → `st = has_nxt ? 14'd1 : 14'd0`; `busy` còn lại → `st = st << 1`. Bất biến:
   `st == (busy ? 1 << s : 0)`. Giữ `s` (dùng cho `commit`, `last_cycle`, prefetch nếu muốn — có thể thay bằng `st[13]`).
2. Ba mux toán hạng (MUL, ALU, CMP) và khối cập nhật w_* / ovf_acc: chọn bằng `st[k]`, KHÔNG dùng `s`. Viết dạng AND-OR
   song song (ví dụ `case (1'b1) // synopsys parallel_case` KHÔNG dùng; dùng `if (st[0]) ... ` độc lập hoặc
   `a_a = ({32{st[0]}} & r_sp) | ({32{st[2]}} & q_y) | ...`) sao cho tổng hợp ra mux one-hot, không bộ ưu tiên.
   Mặc định khi không bit nào bật = 0 như hiện tại. Mux MUL còn điều kiện `busy` — `st` đã bao hàm busy.
3. Các bit theo kênh `aw_en[ch]`, `d_src[ch]`, `first[ch]`, `spw_en[ch]`, `ff_en[ch]`, `slew_en[ch]`: nạp vào thanh ghi
   ở `pf_load` theo `pf_ch` (như r_kp…), thay cho chỉ số `[ch]` tổ hợp. Kiểm tra: các bit này KHÔNG đổi trong lúc BUSY
   (pid_mmio chặn ghi khi BUSY; `first` chỉ đổi ở commit) — nếu `first[ch]` có thể đổi giữa chừng kênh đang chạy thì
   giữ tổ hợp cho riêng nó và ghi lý do vào báo cáo.
4. BẮT BUỘC giữ chú thích `// @op <s> <UNIT> <op>` cho từng op (test tĩnh parse): MỖI op trên MỘT dòng chứa cả chú
   thích; dòng `@op k MUL x` phải chứa `m_sh31 = 1'b0/1'b1` (hoặc dạng `m_sh31` gán hằng trên cùng dòng); dòng `@op k ALU x`
   dùng bypass phải có chữ `q_y` trên cùng dòng. Đọc `model/test_pid_rtl_static.py` trước khi viết.
5. Không thêm khối tính toán, không đổi độ trễ, không đổi port.

## 3. Quy tắc mã
Verilog-2001, không latch, reset bất đồng bộ cho điều khiển, không pragma lint_off, khai báo trước khi dùng.

## 4. Nghiệm thu (worker tự chạy, đúng nguyên văn)
1. Từ `tb/`: `vsim -c -do "set LIB w_ag; do run_pid.do"` -> `[PASS] tb_pid_mmio` và `[PASS] tb_pid_core`, 0 `** Error`.
2. Từ `tb/`: `vsim -c -do "set LIB w_ag; do run_unit.do"` -> 3 dòng `[PASS]`.
3. `python -m pytest model -q` -> 0 failed.
4. `bash scripts/fast_regress.sh --strict pid_core.v` -> `[PASS] fast_regress`.
5. KHÔNG chạy Quartus, KHÔNG chạy OpenLane.

## Phản hồi lỗi cũ
(trống)
