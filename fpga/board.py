"""board.py — ảnh FPGA cho board DE10-Standard (Tuần 10): build sẵn, rồi nạp khi có board.

    python fpga/board.py build hil|f7|bench|ledtest|all     # firmware → fpga/firmware.hex → Quartus → output_files/pid_uav_soc_<tên>.sof
    python fpga/board.py program hil|f7|bench|ledtest    # nạp .sof qua USB-Blaster II (JTAG, mất khi tắt nguồn)
    python fpga/board.py list                       # ảnh đã build, thời điểm, slack setup

Ảnh:
  hil    sw/hil_fw.c, 115200 baud          → HIL (hil/hil_host.py --backend fpga), REQ-07 trên board
  f7     sw/pid_test.c                     → F7 trên silicon: chu kỳ HW3/HW1 (uart_tool.py capture)
  bench  sw/bench_main.c ... -DNO_F32      → SW baseline int64 / shift-add trên silicon (float cần IMEM 32 KB: chỉ mô phỏng)
  ledtest sw/ledtest.c                     → kiểm board KHÔNG cần UART: số chu kỳ, ID, PASS đọc từ LEDR (D25)
Firmware nằm trong ảnh (khởi tạo IMEM lúc tổng hợp), nên mỗi firmware là một lần compile Quartus. Sau mỗi build,
fpga/firmware.hex được trả về firmware bring-up (tb/firmware_bringup.hex) để repo nhất quán.
Cần quartus_sh, quartus_pgm, jtagconfig trong PATH (…\\intelFPGA_lite\\<ver>\\quartus\\bin64) và make + riscv-none-elf-gcc.
"""
from __future__ import annotations

import sys as _sys
for _s in (_sys.stdout, _sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

import argparse
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FPGA = ROOT / "fpga"
OUT = FPGA / "output_files"
BRINGUP = ROOT / "tb" / "firmware_bringup.hex"
PROJECT = "pid_uav_soc"
IMAGES = {
    "hil":   ["SRCS_C=hil_fw.c"],
    "f7":    ["SRCS_C=pid_test.c"],
    "bench": ["SRCS_C=bench_main.c pid_sw.c pid_sw_sa.c pid_float.c", "EXTRA=-DNO_F32"],
    "ledtest": ["SRCS_C=ledtest.c"],
}


def run(cmd: list[str], cwd: Path) -> None:
    print("$ " + " ".join(cmd), flush=True)
    r = subprocess.run(cmd, cwd=cwd)
    if r.returncode != 0:
        raise SystemExit(f"lệnh lỗi (mã {r.returncode}): {' '.join(cmd)}")


def need(tool: str) -> str:
    p = shutil.which(tool)
    if not p:
        raise SystemExit(f"Không thấy {tool} trong PATH")
    return p


def setup_slack() -> str:
    rpt = OUT / f"{PROJECT}.sta.rpt"
    if not rpt.exists():
        return "?"
    txt = rpt.read_text(encoding="utf-8", errors="replace")
    m = re.findall(r"; Slow 1100mV 85C Model Setup Summary ;.*?;\s*CLOCK_50\s*;\s*(-?[\d.]+)", txt, re.S)
    return m[0] if m else "?"


def build(name: str) -> None:
    need("make")
    need("quartus_sh")
    if not BRINGUP.exists():
        raise SystemExit(f"Thiếu {BRINGUP}")
    t0 = time.time()
    run(["make", "-C", "sw", "-B", *IMAGES[name]], ROOT)
    hexf = ROOT / "sw" / "build" / "firmware.hex"
    try:
        shutil.copy(hexf, FPGA / "firmware.hex")
        run(["quartus_sh", "--flow", "compile", PROJECT], FPGA)
    finally:
        shutil.copy(BRINGUP, FPGA / "firmware.hex")          # repo luôn giữ firmware bring-up ở fpga/
    sof = OUT / f"{PROJECT}_{name}.sof"
    shutil.copy(OUT / f"{PROJECT}.sof", sof)
    shutil.copy(hexf, OUT / f"firmware_{name}.hex")         # bản firmware đã nằm trong ảnh, để đối chiếu
    slack = setup_slack()
    print(f"→ {sof.relative_to(ROOT)}  ({time.time() - t0:.0f} s, setup slack Slow 85 °C = {slack} ns)")
    if slack != "?" and float(slack) < 0:
        print("CẢNH BÁO: timing không đạt ở 50 MHz — không dùng ảnh này trên board")


def jtag_target() -> tuple[str, int]:
    out = subprocess.run([need("jtagconfig")], capture_output=True, text=True).stdout
    cable, idx, n = None, None, 0
    for line in out.splitlines():
        m = re.match(r"\s*1\)\s+(.+?)\s*$", line)
        if m:
            cable = m.group(1)
            continue
        if cable and re.match(r"\s+[0-9A-F]{8}\s+\S", line):
            n += 1
            if idx is None and "5CS" in line:
                idx = n
        elif cable and re.match(r"\s*\d\)", line):
            break
    if not cable or not idx:
        print(out or "(jtagconfig không in gì)")
        raise SystemExit("Không thấy cáp USB-Blaster hoặc FPGA 5CS… trong chuỗi JTAG: kiểm cáp mini-USB, nguồn board, "
                         "driver USB-Blaster II; hoặc nạp bằng Programmer GUI")
    return cable, idx


def program(name: str) -> None:
    sof = OUT / f"{PROJECT}_{name}.sof"
    if not sof.exists():
        raise SystemExit(f"Chưa có {sof.relative_to(ROOT)}: python fpga/board.py build {name}")
    cable, idx = jtag_target()
    print(f"cáp: {cable}, FPGA ở vị trí {idx} trong chuỗi JTAG")
    run([need("quartus_pgm"), "-c", cable, "-m", "jtag", "-o", f"p;{sof.relative_to(FPGA).as_posix()}@{idx}"], FPGA)
    print(f"đã nạp {name}. Ảnh mất khi tắt nguồn; bấm KEY[0] để chạy lại firmware từ đầu.")


def cmd_list() -> None:
    for name in IMAGES:
        sof = OUT / f"{PROJECT}_{name}.sof"
        print(f"{name:<6} " + (time.strftime("%Y-%m-%d %H:%M", time.localtime(sof.stat().st_mtime)) + f"  {sof.name}"
                               if sof.exists() else "chưa build"))
    print(f"slack setup của lần compile gần nhất: {setup_slack()} ns")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=("build", "program", "list"))
    ap.add_argument("image", nargs="?", choices=(*IMAGES, "all"))
    a = ap.parse_args()
    if a.cmd == "list":
        cmd_list()
    elif a.cmd == "build":
        for n in (IMAGES if a.image in (None, "all") else [a.image]):
            build(n)
    else:
        if a.image in (None, "all"):
            raise SystemExit("program cần tên một ảnh: hil, f7, bench hoặc ledtest")
        program(a.image)
    return 0


if __name__ == "__main__":
    sys.exit(main())
