"""uart_tool.py — kiểm đường UART trước khi chạy HIL trên board (Tuần 10).

    python hil/uart_tool.py list                              # liệt kê cổng COM
    python hil/uart_tool.py loopback --port COM5              # adapter tự nối TX↔RX (chưa cắm board)
    python hil/uart_tool.py ping --port COM5 [-n 20]          # board chạy sw/hil_fw.c: PING, đo thời gian khứ hồi
    python hil/uart_tool.py capture --port COM5 -o board_f7.txt [--until END --timeout 30]
                                                              # ghi log text (pid_test.c, bench_main.c)

Thứ tự khi có board: list → loopback (chỉ adapter) → nối board, nạp ảnh HIL → ping → hil_host.py --backend fpga.
capture: bấm KEY[0] (reset) sau khi lệnh đã chạy để không mất dòng đầu; dừng khi gặp dòng --until hoặc hết giờ.
"""
from __future__ import annotations

import sys as _sys
for _s in (_sys.stdout, _sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

import argparse
import os
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))


def open_port(port: str, baud: int, timeout: float):
    try:
        import serial  # noqa: PLC0415
    except ImportError as e:
        raise SystemExit("Thiếu pyserial: .venv\\Scripts\\python.exe -m pip install pyserial") from e
    try:
        return serial.Serial(port, baud, timeout=timeout)
    except serial.SerialException as e:
        raise SystemExit(f"Không mở được {port}: {e}\n(cổng đúng chưa? đang mở trong PuTTY/terminal khác?)") from e


def cmd_list(_a) -> int:
    try:
        from serial.tools import list_ports  # noqa: PLC0415
    except ImportError as e:
        raise SystemExit("Thiếu pyserial") from e
    ports = list(list_ports.comports())
    if not ports:
        print("Không thấy cổng serial nào. Cắm adapter, kiểm driver (CP210x / CH340 / FTDI) trong Device Manager.")
        return 1
    for p in ports:
        print(f"{p.device:<12} {p.description}  [{p.hwid}]")
    return 0


def cmd_loopback(a) -> int:
    ser = open_port(a.port, a.baud, 0.5)
    ser.reset_input_buffer()
    data = os.urandom(a.bytes)
    t0 = time.time()
    got = bytearray()
    for i in range(0, len(data), 64):
        chunk = data[i:i + 64]
        ser.write(chunk)
        got += ser.read(len(chunk))
    dt = time.time() - t0
    ser.close()
    if not got:
        print("LOOPBACK FAIL: không nhận được byte nào. Đã nối dây TX của adapter với RX của chính nó chưa?")
        return 1
    bad = sum(x != y for x, y in zip(data, got)) + abs(len(data) - len(got))
    print(f"gửi {len(data)} byte, nhận {len(got)}, sai {bad}, {len(data) * 10 / dt:.0f} bit/s hiệu dụng")
    print("LOOPBACK PASS" if bad == 0 else "LOOPBACK FAIL")
    return 0 if bad == 0 else 1


def cmd_ping(a) -> int:
    import hil_host as H  # noqa: PLC0415
    ser = open_port(a.port, a.baud, a.timeout)
    time.sleep(0.1)
    pending = ser.read(ser.in_waiting or 0)
    if pending:
        fr, _ = H.parse_frames(pending)
        if any(t == H.T_READY for t, _ in fr):
            print("nhận khung READY (board vừa reset)")
    rtts, fails, got = [], 0, 0
    for i in range(a.n):
        ser.write(H.frame(H.T_PING))
        t0 = time.perf_counter()
        raw = ser.read(3 + 7 + 1)
        rtts.append((time.perf_counter() - t0) * 1e3)
        fr, err = H.parse_frames(raw)
        if err or not fr or fr[-1][0] != (H.T_PING | 0x80):
            fails += 1
            print(f"PING {i}: trả lời lạ {raw.hex() or '(không có)'} {err}")
            if not raw:
                break
            continue
        ident, ver, bdiv = struct.unpack("<IBH", fr[-1][1])
        if i == 0:
            print(f"ID 0x{ident:08x} ({'PID Engine ok' if ident == H.PID_ID else 'SAI'}), firmware HIL v{ver}, "
                  f"BAUDDIV {bdiv} (= {50e6 / bdiv:.0f} baud ở 50 MHz)")
        if ident != H.PID_ID:
            fails += 1
        else:
            got += 1
    ser.close()
    if got == 0:
        print("PING FAIL: không có trả lời. Kiểm: ảnh FPGA có hil_fw.c (115200)? TX/RX đảo? GND chung? KEY[0]?")
        return 1
    print(f"{got}/{a.n} PING ok, khứ hồi min {min(rtts):.2f} / max {max(rtts):.2f} ms")
    return 0 if got == a.n else 1


def cmd_capture(a) -> int:
    ser = open_port(a.port, a.baud, 0.2)
    out = Path(a.o)
    print(f"ghi {a.port} → {out}; bấm KEY[0] trên board để chạy lại firmware từ đầu (Ctrl+C để dừng)")
    t_end = time.time() + a.timeout
    buf = b""
    try:
        with open(out, "wb") as f:
            while time.time() < t_end:
                b = ser.read(256)
                if not b:
                    continue
                f.write(b)
                f.flush()
                sys.stdout.write(b.decode("ascii", errors="replace"))
                sys.stdout.flush()
                buf = (buf + b)[-4096:]
                if a.until and a.until.encode() in buf:
                    time.sleep(0.2)
                    f.write(ser.read(ser.in_waiting or 0))
                    break
    except KeyboardInterrupt:
        pass
    ser.close()
    done = bool(a.until) and a.until.encode() in buf
    for per in range(2, 257):                       # adapter/driver kẹt: phát lại một khúc cũ liên tục
        if len(buf) >= 4 * per and buf[-4 * per:] == buf[-per:] * 4:
            print(f"\nCẢNH BÁO: dữ liệu là một khúc {per} byte lặp lại liên tục ({buf[-per:][:40]!r}...). Adapter USB-UART "
                  "hoặc driver đang phát lại buffer cũ, không phải board. Đóng mọi chương trình đang mở cổng, rút cắm lại "
                  "adapter, chạy capture TRƯỚC rồi mới bấm KEY[0].")
            return 1
    print(f"\n→ {out} ({out.stat().st_size} byte){'' if done else ' — chưa thấy dòng ' + repr(a.until)}")
    return 0 if done or not a.until else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    for name in ("loopback", "ping", "capture"):
        p = sub.add_parser(name)
        p.add_argument("--port", required=True)
        p.add_argument("--baud", type=int, default=115200)
        if name == "loopback":
            p.add_argument("--bytes", type=int, default=4096)
        if name == "ping":
            p.add_argument("-n", type=int, default=20)
            p.add_argument("--timeout", type=float, default=1.0)
        if name == "capture":
            p.add_argument("-o", required=True)
            p.add_argument("--until", default="END")
            p.add_argument("--timeout", type=float, default=60.0)
    a = ap.parse_args()
    return {"list": cmd_list, "loopback": cmd_loopback, "ping": cmd_ping, "capture": cmd_capture}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
