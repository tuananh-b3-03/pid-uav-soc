"""hil_host.py — host của vòng HIL (Tuần 9–10): plant chạy ở PC, PID chạy trên SoC.

    python hil/hil_host.py --backend golden [--scenario E1 ...|all]     # Golden Model (tham chiếu)
    python hil/hil_host.py --backend sim    [--scenario ...]            # RTL SoC trong ModelSim (replay)
    python hil/hil_host.py --backend fpga --port COM5 [--scenario ...]  # board DE10-Standard qua UART
    python hil/hil_host.py compare hil/logs/E1_golden.csv hil/logs/E1_fpga.csv

Mỗi bước (Ts = 1 ms, lock-step, không cần thời gian thực): host đọc gyro của plant 3 trục, lượng tử Q16.16,
gửi khung STEP (SEQ, R[3], Y[3]); thiết bị trả U[3] + STATUS + chu kỳ; host áp u vào plant (ZOH, RK4).
Giao thức khung: sw/hil_fw.c và docs/decisions.md D22.

Backend:
  golden  thiết bị = Golden Model v1.0 (model/pid_fixed.py), 3 kênh độc lập.
  fpga    thiết bị = board (pyserial). Golden chạy song song ("shadow") với cùng đầu vào: mọi sai khác U,
          SAT/AWF/OVF bị đếm ngay ở bước xảy ra (REQ-07).
  sim     chạy vòng kín với Golden, ghi mọi byte host→SoC thành tb/hil_stim_<id>.hex (lock-step theo số byte
          trả lời), chạy tb_soc trong ModelSim với firmware HIL, rồi so từng khung trả lời của RTL với khung
          Golden. Plant tất định (seed cố định) nên: RTL trả đúng từng khung ⇔ vòng kín với RTL trùng vòng kín
          Golden (đến khung sai đầu tiên hai vòng giống hệt nhau). Cần tb/firmware.hex = hil_fw.c build với
          -DHIL_BAUDDIV=8 (make hil_fw_sim).

Ra: hil/logs/<id>_<backend>.csv (từng bước); tóm tắt + metric ở results/w9_hil_<golden|sim>.csv hoặc
    results/w10_hil_board.csv (fpga); hình results/plots/w9_hil.png hoặc w10_hil_board.png (khi chạy đủ E1, E2a/b,
    E3a/b). Thoát mã 1 nếu có mismatch, lỗi STATUS hoặc lỗi giao tiếp.
"""
from __future__ import annotations

import sys as _sys
for _s in (_sys.stdout, _sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

import argparse
import csv
import json
import shutil
import struct
import subprocess
import sys
import time
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "model"))
from fixed import from_q, to_q  # noqa: E402
from pid_fixed import FLAG_AWF, FLAG_OVF, FLAG_SAT, PidFixedCfg, PidFixedChannel  # noqa: E402
from plant import DEFAULT_AXES, RateAxis  # noqa: E402
from pid_float import PidGains  # noqa: E402
from run_w1_step import GAINS, TARGET  # noqa: E402

TS = 1e-3
AXES = ("roll", "pitch", "yaw")
SCEN_DIR = ROOT / "hil" / "scenarios"
LOGS = ROOT / "hil" / "logs"
TB = ROOT / "tb"
RESULTS = ROOT / "results"

# ---------------------------------------------------------------- giao thức (khớp sw/hil_fw.c)
SYNC = 0xA5
T_PING, T_CFG, T_STEP, T_RESET, T_CFG_LIVE, T_READY, T_ERR = 0x01, 0x02, 0x03, 0x04, 0x05, 0x80, 0xFF
ERR_NAMES = {1: "CRC", 2: "LEN", 3: "TYPE", 4: "OVERRUN", 5: "NOPID"}
PID_ID = 0x50494411
ST_BUSY, ST_DONE, ST_START_ERR, ST_WERR = 1 << 0, 1 << 1, 1 << 2, 1 << 3
ST_FLAGS = 0x00077700            # SAT[10:8] | AWF[14:12] | OVF[18:16]: so với Golden
ST_CFG_ERR = 0x00700000
CYCLE_3CH = 42


def _crc8_table() -> list[int]:
    t = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        t.append(c)
    return t


CRC8 = _crc8_table()


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c = CRC8[c ^ b]
    return c


def frame(ftype: int, payload: bytes = b"") -> bytes:
    body = bytes((ftype, len(payload))) + payload
    return bytes((SYNC,)) + body + bytes((crc8(body),))


def parse_frames(data: bytes) -> tuple[list[tuple[int, bytes]], list[str]]:
    """Tách luồng byte thành các khung (type, payload). Trả cả danh sách lỗi khung (CRC, rác)."""
    out, errs, i = [], [], 0
    while i < len(data):
        if data[i] != SYNC:
            errs.append(f"byte rác 0x{data[i]:02x} tại {i}")
            i += 1
            continue
        if i + 3 > len(data):
            errs.append(f"khung cụt tại {i}")
            break
        ftype, n = data[i + 1], data[i + 2]
        if i + 4 + n > len(data):
            errs.append(f"khung cụt tại {i} (type 0x{ftype:02x}, len {n})")
            break
        body = data[i + 1:i + 3 + n]
        if crc8(body) != data[i + 3 + n]:
            errs.append(f"CRC sai tại {i} (type 0x{ftype:02x})")
        out.append((ftype, bytes(data[i + 3:i + 3 + n])))
        i += 4 + n
    return out, errs


def mode_word(aw_en, d_on_meas) -> int:
    m = 0
    for k in range(3):
        m |= (int(aw_en[k]) << (8 + k)) | (int(d_on_meas[k]) << (12 + k))
    return m


def cfg_payload(mode: int, cfgs: list[PidFixedCfg]) -> bytes:
    words = [c for cf in cfgs for c in (cf.kp, cf.ki_ts, cf.kd_a, cf.kd_b, cf.out_max, cf.out_min,
                                         cf.i_max, cf.i_min)]
    return struct.pack("<I24i", mode, *words)


def step_payload(seq: int, r: list[int], y: list[int]) -> bytes:
    return struct.pack("<H6i", seq & 0xFFFF, *r, *y)


@dataclass
class StepReply:
    seq: int
    u: list[int]
    status: int
    cyc: int | None = None          # chu kỳ CPU (ghi SP → đọc xong OUT), chỉ thiết bị thật/RTL
    cycle_last: int | None = None

    @staticmethod
    def decode(p: bytes) -> "StepReply":
        seq, u0, u1, u2, st, cyc, cl = struct.unpack("<H3iIHB", p)
        return StepReply(seq, [u0, u1, u2], st, cyc, cl)

    def encode(self) -> bytes:
        return struct.pack("<H3iIHB", self.seq & 0xFFFF, *self.u, self.status, self.cyc or 0,
                           self.cycle_last or 0)


# ---------------------------------------------------------------- thiết bị
class GoldenDevice:
    """3 kênh Golden v1.0, hành vi như firmware + PID Engine (STATUS dựng lại từ cờ trace)."""
    name = "golden"

    def __init__(self) -> None:
        self.ch: list[PidFixedChannel] = []
        self.status = 0x70

    def configure(self, mode: int, cfgs: list[PidFixedCfg]) -> int:
        self.ch = [PidFixedChannel(c, d_on_meas=bool(mode >> (12 + k) & 1), aw_en=bool(mode >> (8 + k) & 1))
                   for k, c in enumerate(cfgs)]
        self.status = 0x70                                       # FIRST = 0b111, DONE = 0
        return self.status

    def reset(self) -> int:
        for c in self.ch:
            c.reset()
        self.status = (self.status & ~ST_FLAGS) | 0x70
        return self.status

    def configure_live(self, mode: int, cfgs: list[PidFixedCfg]) -> int:
        """Ghi cấu hình + MODE mà không SOFT_RST: I, D, Y_PREV, E_PREV, FIRST giữ nguyên (gain scheduling)."""
        for k, (ch, c) in enumerate(zip(self.ch, cfgs)):
            ch.cfg = c
            ch.aw_en = bool(mode >> (8 + k) & 1)
            ch.d_on_meas = bool(mode >> (12 + k) & 1)
        return self.status

    def step(self, seq: int, r: list[int], y: list[int]) -> StepReply:
        u, st = [], ST_DONE
        for k, c in enumerate(self.ch):
            uk, tr = c.step(r[k], y[k])
            u.append(uk)
            f = tr["flags"]
            st |= (bool(f & FLAG_SAT) << (8 + k)) | (bool(f & FLAG_AWF) << (12 + k)) | (bool(f & FLAG_OVF) << (16 + k))
        self.status = st
        return StepReply(seq, u, st, None, CYCLE_3CH)

    def close(self) -> None:
        pass


class SerialDevice:
    """Board qua UART (pyserial). Mỗi yêu cầu chờ đúng một khung trả lời."""
    name = "fpga"

    def __init__(self, port: str, baud: int, timeout: float) -> None:
        try:
            import serial  # noqa: PLC0415
        except ImportError as e:
            raise SystemExit("Thiếu pyserial: .venv\\Scripts\\python.exe -m pip install pyserial") from e
        self.ser = serial.Serial(port, baud, timeout=timeout)
        time.sleep(0.1)
        self.ser.reset_input_buffer()                         # bỏ khung READY (nếu board vừa reset)
        p = self._xfer(T_PING, b"")
        ident, ver, bdiv = struct.unpack("<IBH", p)
        if ident != PID_ID:
            raise SystemExit(f"PING: ID = 0x{ident:08x}, cần 0x{PID_ID:08x}")
        print(f"board: PID Engine ID ok, firmware HIL v{ver}, BAUDDIV {bdiv}")

    def _read_frame(self) -> tuple[int, bytes]:
        while True:
            b = self.ser.read(1)
            if not b:
                raise TimeoutError("không có trả lời (kiểm dây UART, baud, firmware hil_fw.c trong IMEM)")
            if b[0] == SYNC:
                break
        hdr = self.ser.read(2)
        if len(hdr) < 2:
            raise TimeoutError("khung cụt")
        ftype, n = hdr
        rest = self.ser.read(n + 1)
        if len(rest) < n + 1:
            raise TimeoutError("khung cụt")
        if crc8(hdr + rest[:n]) != rest[n]:
            raise IOError(f"CRC sai ở khung trả lời type 0x{ftype:02x}")
        return ftype, rest[:n]

    def _xfer(self, ftype: int, payload: bytes) -> bytes:
        self.ser.write(frame(ftype, payload))
        while True:
            t, p = self._read_frame()
            if t == T_READY:                                  # board reset giữa chừng
                raise IOError("board vừa reset (nhận READY giữa phiên)")
            if t == T_ERR:
                raise IOError(f"firmware báo lỗi {ERR_NAMES.get(p[0], p[0])} cho type 0x{p[1]:02x}")
            if t != (ftype | 0x80):
                raise IOError(f"trả lời type 0x{t:02x}, chờ 0x{ftype | 0x80:02x}")
            return p

    def configure(self, mode: int, cfgs: list[PidFixedCfg]) -> int:
        return struct.unpack("<I", self._xfer(T_CFG, cfg_payload(mode, cfgs)))[0]

    def reset(self) -> int:
        return struct.unpack("<I", self._xfer(T_RESET, b""))[0]

    def configure_live(self, mode: int, cfgs: list[PidFixedCfg]) -> int:
        return struct.unpack("<I", self._xfer(T_CFG_LIVE, cfg_payload(mode, cfgs)))[0]

    def step(self, seq: int, r: list[int], y: list[int]) -> StepReply:
        return StepReply.decode(self._xfer(T_STEP, step_payload(seq, r, y)))

    def close(self) -> None:
        self.ser.close()


class RecordingDevice(GoldenDevice):
    """Golden + ghi kịch bản byte cho tb_soc (backend sim)."""
    name = "sim"

    def __init__(self) -> None:
        super().__init__()
        self.stim: list[int] = [0x100 | 4]                     # chờ READY (4 byte)
        self.expect: list[tuple[int, bytes]] = [(T_READY, b"")]
        self._req(T_PING, b"", struct.pack("<IBH", PID_ID, 1, 8))

    def _req(self, ftype: int, payload: bytes, reply: bytes) -> None:
        self.stim += list(frame(ftype, payload))
        self.stim.append(0x100 | len(frame(ftype | 0x80, reply)))
        self.expect.append((ftype | 0x80, reply))

    def configure(self, mode: int, cfgs: list[PidFixedCfg]) -> int:
        st = super().configure(mode, cfgs)
        self._req(T_CFG, cfg_payload(mode, cfgs), struct.pack("<I", st))
        return st

    def reset(self) -> int:
        st = super().reset()
        self._req(T_RESET, b"", struct.pack("<I", st))
        return st

    def configure_live(self, mode: int, cfgs: list[PidFixedCfg]) -> int:
        st = super().configure_live(mode, cfgs)
        self._req(T_CFG_LIVE, cfg_payload(mode, cfgs), struct.pack("<I", st))
        return st

    def step(self, seq: int, r: list[int], y: list[int]) -> StepReply:
        rep = super().step(seq, r, y)
        self._req(T_STEP, step_payload(seq, r, y), rep.encode())
        return rep

    def write_stim(self, path: Path) -> None:
        path.write_text("\n".join(f"{v:03x}" for v in self.stim + [0xF00]) + "\n", encoding="ascii",
                        newline="\n")


# ---------------------------------------------------------------- kịch bản và vòng kín
def load_scenario(sid: str) -> dict:
    hits = sorted(SCEN_DIR.glob(f"{sid}_*.json")) + sorted(SCEN_DIR.glob(f"{sid}.json"))
    if not hits:
        raise SystemExit(f"Không có kịch bản {sid} trong {SCEN_DIR.relative_to(ROOT)}")
    return json.loads(hits[0].read_text(encoding="utf-8"))


def all_ids(backend: str = "golden") -> list[str]:
    """Mọi kịch bản; với sim bỏ các kịch bản dài đánh dấu "sim": false (chạy trên board, hoặc gọi tên rõ ràng)."""
    ids = []
    for p in sorted(SCEN_DIR.glob("*.json")):
        sc = json.loads(p.read_text(encoding="utf-8"))
        if backend == "sim" and sc.get("sim", True) is False:
            continue
        ids.append(p.stem.split("_")[0])
    return ids


def pw(table, t: float) -> float:
    """Bảng hằng từng đoạn [[t0, v0], [t1, v1], ...] tại thời điểm t."""
    v = 0.0
    for t0, val in table:
        if t >= t0 - 1e-12:
            v = val
    return v


def axis_gains(a: str, g: dict | None) -> PidGains:
    """Gain danh định (run_w1_step.GAINS) hoặc {"kp", "ki", "kd", "tf"} của kịch bản; giới hạn giữ mặc định."""
    if not g:
        return GAINS[a]
    return replace(GAINS[a], **{k: float(v) for k, v in g.items()})


def scenario_cfgs(sc: dict, gains: dict | None = None) -> list[PidFixedCfg]:
    cfgs = []
    for a in AXES:
        ax = sc["axes"].get(a, {})
        g = (gains or {}).get(a, ax.get("gains"))
        c = PidFixedCfg.from_gains(axis_gains(a, g), TS)
        for k, v in ax.get("cfg", {}).items():
            setattr(c, k, to_q(v) if isinstance(v, float) else v)
        cfgs.append(c)
    return cfgs


def axis_plant(a: str, sc: dict):
    """Plant tham chiếu, hoặc {"J", "tau_m", "k_u"} tuyệt đối của kịch bản (sweep plant)."""
    pl = sc["axes"].get(a, {}).get("plant")
    return replace(DEFAULT_AXES[a], **{k: float(v) for k, v in pl.items()}) if pl else DEFAULT_AXES[a]


@dataclass
class RunLog:
    sid: str
    backend: str
    rows: list[dict] = field(default_factory=list)
    mismatch: int = 0
    first_mismatch: str = ""
    errors: list[str] = field(default_factory=list)


def run_loop(sc: dict, dev, shadow: GoldenDevice | None, n_steps: int | None) -> RunLog:
    log = RunLog(sc["id"], dev.name)
    params = [axis_plant(a, sc) for a in AXES]
    plants = [RateAxis(p, np.random.default_rng(sc.get("seed", 1) + k)) for k, p in enumerate(params)]
    mode = mode_word(sc["aw_en"], sc["d_on_meas"])
    cfgs = scenario_cfgs(sc)
    st = dev.configure(mode, cfgs)
    if shadow is not None:
        shadow.configure(mode, cfgs)
    if st & ST_CFG_ERR:
        raise SystemExit(f"{sc['id']}: CFG_ERR (STATUS 0x{st:08x})")
    n = int(round(sc["t_end"] / TS)) if n_steps is None else min(n_steps, int(round(sc["t_end"] / TS)))
    ax = sc["axes"]
    events = {int(round(ev["t"] / TS)): ev for ev in sc.get("events", [])}
    for k in range(n):
        t = k * TS
        ev = events.get(k)
        if ev and ev["type"] == "cfg_live":                  # đổi gain/MODE giữa chuyến bay, không reset trạng thái
            mode = mode_word(ev.get("aw_en", sc["aw_en"]), ev.get("d_on_meas", sc["d_on_meas"]))
            cfgs = scenario_cfgs(sc, ev.get("gains"))
            st = dev.configure_live(mode, cfgs)
            if shadow is not None:
                shadow.configure_live(mode, cfgs)
            if st & (ST_CFG_ERR | ST_WERR):
                log.errors.append(f"k={k}: STATUS 0x{st:08x} sau CFG_LIVE")
        r = [pw(ax.get(a, {}).get("r", [[0, 0]]), t) for a in AXES]
        rq = [to_q(v) for v in r]
        yq = [to_q(p.measure(sc.get("noise", False))) for p in plants]
        w = [p.omega_dps for p in plants]
        rep = dev.step(k, rq, yq)
        if rep.seq != (k & 0xFFFF):
            log.errors.append(f"k={k}: SEQ {rep.seq}")
        if shadow is not None:
            g = shadow.step(k, rq, yq)
            bad = [i for i in range(3) if rep.u[i] != g.u[i]]
            if bad or (rep.status & ST_FLAGS) != (g.status & ST_FLAGS):
                log.mismatch += 1
                if not log.first_mismatch:
                    log.first_mismatch = (f"k={k} u={rep.u} golden={g.u} status=0x{rep.status:08x} "
                                          f"golden=0x{g.status:08x}")
        if not (rep.status & ST_DONE) or rep.status & (ST_START_ERR | ST_WERR):
            log.errors.append(f"k={k}: STATUS 0x{rep.status:08x}")
        row = {"k": k, "t": round(t, 6)}
        for i, a in enumerate(AXES):
            row.update({f"r_{a}": rq[i], f"y_{a}": yq[i], f"u_{a}": rep.u[i], f"w_{a}": repr(w[i])})
        row.update(status=f"0x{rep.status:08x}", cyc=rep.cyc if rep.cyc is not None else "",
                   cycle_last=rep.cycle_last if rep.cycle_last is not None else "")
        log.rows.append(row)
        for i, a in enumerate(AXES):
            p = params[i]
            d = pw(ax.get(a, {}).get("dist_nm", [[0, 0]]), t)
            d += pw(ax.get(a, {}).get("dist_frac", [[0, 0]]), t) * p.k_u * from_q(cfgs[i].out_max)
            plants[i].step(from_q(rep.u[i]), TS, d)
    return log


def write_log(log: RunLog) -> Path:
    LOGS.mkdir(parents=True, exist_ok=True)
    path = LOGS / f"{log.sid}_{log.backend}.csv"
    with open(path, "w", newline="", encoding="utf-8") as f:
        wr = csv.DictWriter(f, fieldnames=list(log.rows[0].keys()))
        wr.writeheader()
        wr.writerows(log.rows)
    return path


def read_log(path: Path) -> list[dict]:
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


# ---------------------------------------------------------------- backend sim: so khung RTL với Golden
def sim_check(rec: RecordingDevice, log: RunLog, tx_path: Path) -> None:
    if not tx_path.exists():
        log.errors.append(f"không có {tx_path.name} (vsim không chạy?)")
        return
    data = bytes(int(l, 16) for l in tx_path.read_text().split() if l.strip() and "x" not in l.lower())
    frames, ferr = parse_frames(data)
    log.errors += ferr[:5]
    if len(frames) < len(rec.expect):
        log.errors.append(f"RTL trả {len(frames)} khung, cần {len(rec.expect)}")
    cycs = []
    step_i = 0
    for i, (exp_t, exp_p) in enumerate(rec.expect):
        if i >= len(frames):
            break
        t, p = frames[i]
        if t != exp_t:
            msg = f"khung {i}: type 0x{t:02x}, cần 0x{exp_t:02x}"
            if t == T_ERR and len(p) >= 2:
                msg += f" (lỗi {ERR_NAMES.get(p[0], p[0])} cho type 0x{p[1]:02x})"
            log.errors.append(msg)
            if t == T_ERR:
                break
            continue
        if t == T_PING | 0x80:
            ident, ver, bdiv = struct.unpack("<IBH", p)
            if ident != PID_ID:
                log.errors.append(f"PING ID 0x{ident:08x}")
            print(f"  RTL: ID 0x{ident:08x}, firmware HIL v{ver}, BAUDDIV {bdiv}")
        elif t in (T_CFG | 0x80, T_RESET | 0x80, T_CFG_LIVE | 0x80):
            st = struct.unpack("<I", p)[0]
            if st & (ST_CFG_ERR | ST_START_ERR | ST_WERR):
                log.errors.append(f"khung {i}: STATUS 0x{st:08x} sau CFG/RESET")
        elif t == T_STEP | 0x80:
            got, exp = StepReply.decode(p), StepReply.decode(exp_p)
            if got.u != exp.u or (got.status & ST_FLAGS) != (exp.status & ST_FLAGS) or got.seq != exp.seq:
                log.mismatch += 1
                if not log.first_mismatch:
                    log.first_mismatch = (f"k={exp.seq} u={got.u} golden={exp.u} status=0x{got.status:08x} "
                                          f"golden=0x{exp.status:08x}")
            if not (got.status & ST_DONE) or got.status & (ST_START_ERR | ST_WERR):
                log.errors.append(f"k={exp.seq}: STATUS 0x{got.status:08x}")
            if got.cycle_last != CYCLE_3CH:
                log.errors.append(f"k={exp.seq}: CYCLE_LAST {got.cycle_last}")
            if step_i < len(log.rows):
                log.rows[step_i].update(status=f"0x{got.status:08x}", cyc=got.cyc, cycle_last=got.cycle_last)
            cycs.append(got.cyc)
            step_i += 1
    if step_i != len(log.rows):
        log.errors.append(f"RTL trả {step_i}/{len(log.rows)} khung STEP")


def run_vsim(sid: str, stim: Path, tx: Path, vsim: str, max_wait: int, baud_div: int = 8) -> Path:
    do = (f"set PID 1; set FW 1; set STIM {stim.name}; set UOUT {tx.name}; set BAUD {baud_div}; "
          f"set CYC {max_wait}; do run_tb.do")
    logf = TB / f"hil_{sid}.log"
    if tx.exists():
        tx.unlink()
    t0 = time.time()
    subprocess.run([vsim, "-c", "-do", do, "-l", logf.name], cwd=TB, stdout=subprocess.DEVNULL,
                   stderr=subprocess.STDOUT, check=False)
    txt = logf.read_text(encoding="utf-8", errors="replace") if logf.exists() else ""
    line = next((l for l in txt.splitlines() if "HIL replay" in l and "sent" in l), "")
    print(f"  vsim {time.time() - t0:.0f} s: {line.strip('# ').strip() or 'không thấy dòng kết thúc, xem ' + logf.name}")
    return logf


# ---------------------------------------------------------------- metric
def arrays(rows: list[dict], a: str) -> dict[str, np.ndarray]:
    return {"t": np.array([float(r["t"]) for r in rows]),
            "r": np.array([from_q(int(r[f"r_{a}"])) for r in rows]),
            "w": np.array([float(r[f"w_{a}"]) for r in rows]),
            "u": np.array([from_q(int(r[f"u_{a}"])) for r in rows]),
            "sat": np.array([(int(r["status"], 16) >> (8 + AXES.index(a))) & 1 for r in rows], dtype=float)}


def window_metrics(s: dict[str, np.ndarray], t0: float, t1: float) -> dict:
    """Bước setpoint tại t0 (từ r trước t0 sang r tại t0), xét đến t1: rise 10–90 %, vọt lố, settle ±5 %."""
    t = s["t"]
    k0 = int(np.searchsorted(t, t0 - 1e-9))
    win = (t >= t0 - 1e-9) & (t < t1 - 1e-9)
    r0, r1 = s["r"][k0 - 1], s["r"][k0]
    amp = r1 - r0
    if amp == 0:
        return {}
    y = (s["w"][win] - r0) / amp
    tw = t[win] - t0

    def first(level: float) -> float:
        i = np.nonzero(y >= level)[0]
        return float(tw[i[0]]) if i.size else float("inf")

    out_i = np.nonzero(np.abs(y - 1.0) > 0.05)[0]
    settle = 0.0 if not out_i.size else (float(tw[out_i[-1] + 1]) if out_i[-1] + 1 < tw.size else float("inf"))
    rise = first(0.9) - first(0.1)
    return {"rise_ms": round(1e3 * rise, 1) if np.isfinite(rise) else "inf",
            "overshoot_pct": round(100 * max(0.0, float(y.max()) - 1.0), 1),
            "settle_ms": round(1e3 * settle, 1) if np.isfinite(settle) else "inf",
            "du_at_step": round(float(s["u"][k0] - s["u"][k0 - 1]), 1)}


def metrics(sc: dict, rows: list[dict]) -> dict:
    m: dict = {}
    full = int(round(sc["t_end"] / TS))
    if len(rows) < full:                                  # --steps: kịch bản bị cắt, metric không có nghĩa
        return {"note": f"cắt còn {len(rows)}/{full} bước, bỏ qua metric"}
    if sc["metric"] == "step":
        from run_w1_step import step_metrics  # noqa: PLC0415
        ok = True
        for a in AXES:
            s = arrays(rows, a)
            amp = sc["axes"][a]["r"][-1][1]
            sm = step_metrics(s, amp)
            tg = TARGET[a]
            pa = (sm["rise_ms"] <= tg["rise_ms"] and sm["overshoot_pct"] <= tg["overshoot_pct"]
                  and sm["settle_ms"] <= tg["settle_ms"])
            ok &= pa
            m[a] = (f"rise {sm['rise_ms']:.0f} ms, OS {sm['overshoot_pct']:.1f} %, settle {sm['settle_ms']:.0f} ms"
                    f" -> {'ĐẠT' if pa else 'KHÔNG ĐẠT'}")
        m["spec4"] = "ĐẠT" if ok else "KHÔNG ĐẠT"
    elif sc["metric"] == "antiwindup":
        from w3_antiwindup import aw_metrics  # noqa: PLC0415
        a = sc["metric_axis"]
        s = arrays(rows, a)
        amp = sc["axes"][a]["r"][-1][1]
        t_exit, os_pct, t_set = aw_metrics(np.column_stack([s["t"], s["r"], s["w"], s["u"], s["sat"]]), amp)
        m.update(axis=a, t_exit_ms=round(1e3 * float(t_exit), 1), overshoot_pct=round(float(os_pct), 1),
                 t_settle_ms=round(1e3 * t_set, 1) if np.isfinite(t_set) else "inf",
                 sat_ms=int(s["sat"].sum()))
    elif sc["metric"] == "windows":
        for t0, t1, lbl in sc["windows"]:
            for a in AXES:
                wm = window_metrics(arrays(rows, a), t0, t1)
                if wm:                                   # trục không có bước setpoint trong cửa sổ: bỏ
                    m[f"{a} @{int(t0 * 1e3)} ms ({lbl})"] = wm
        for ev in sc.get("events", []):
            k = int(round(ev["t"] / TS))
            if 0 < k < len(rows):
                m[f"Δu tại CFG_LIVE {int(ev['t'] * 1e3)} ms"] = {
                    a: round(from_q(int(rows[k][f"u_{a}"])) - from_q(int(rows[k - 1][f"u_{a}"])), 1) for a in AXES}
    elif sc["metric"] == "soak":
        st = np.array([int(r["status"], 16) for r in rows])
        for i, a in enumerate(AXES):
            s = arrays(rows, a)
            e = s["r"] - s["w"]
            m[a] = {"rms_err_dps": round(float(np.sqrt(np.mean(e ** 2))), 2),
                    "max_abs_u": round(float(np.abs(s["u"]).max()), 1),
                    "sat_pct": round(100 * float(((st >> (8 + i)) & 1).mean()), 2),
                    "awf_steps": int(((st >> (12 + i)) & 1).sum()), "ovf_steps": int(((st >> (16 + i)) & 1).sum())}
    elif sc["metric"] == "dkick":
        k0 = int(round(sc["axes"]["roll"]["r"][-1][0] / TS))
        for a in AXES:
            s = arrays(rows, a)
            m[a] = {"u_before": round(float(s["u"][k0 - 1]), 1), "u_step": round(float(s["u"][k0]), 1),
                    "du_step": round(float(s["u"][k0] - s["u"][k0 - 1]), 1), "sat_step": int(s["sat"][k0])}
    return m


# ---------------------------------------------------------------- main
def cmd_compare(a: Path, b: Path) -> int:
    ra, rb = read_log(a), read_log(b)
    keys = [f"{p}_{x}" for x in AXES for p in ("r", "y", "u")]
    n = min(len(ra), len(rb))
    bad = [i for i in range(n) if any(ra[i][k] != rb[i][k] for k in keys)]
    print(f"{a.name} vs {b.name}: {n} bước (độ dài {len(ra)} / {len(rb)}), khác nhau {len(bad)} bước")
    if bad:
        i = bad[0]
        print(f"  bước đầu tiên khác: k={ra[i]['k']}: " +
              ", ".join(f"{k} {ra[i][k]} / {rb[i][k]}" for k in keys if ra[i][k] != rb[i][k]))
    ok = not bad and len(ra) == len(rb)
    print(f"REQ-07 (0 mismatch): {'ĐẠT' if ok else 'KHÔNG ĐẠT'}")
    return 0 if ok else 1


def plot_all(logs: dict[str, list[dict]], backend: str) -> Path | None:
    need = ("E1", "E2a", "E2b", "E3a", "E3b")
    if not all(s in logs for s in need):
        return None
    import matplotlib  # noqa: PLC0415
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # noqa: PLC0415
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.grid": True, "grid.color": "#e4e4e0", "grid.linewidth": 0.6})
    c1, c2, cr = "#2a78d6", "#eb6834", "#8a8a85"
    fig, ax = plt.subplots(2, 3, figsize=(11, 5.6), constrained_layout=True)
    for j, a in enumerate(AXES):
        s = arrays(logs["E1"], a)
        ax[0, j].plot(s["t"] * 1e3, s["r"], color=cr, lw=1, ls="--", label="r")
        ax[0, j].plot(s["t"] * 1e3, s["w"], color=c1, lw=1.4, label="ω (plant)")
        ax[0, j].set_title(f"E1 {a}: step + nhiễu tải")
        ax[0, j].set_xlabel("t (ms)")
    ax[0, 0].set_ylabel("deg/s")
    ax[0, 0].legend(frameon=False, loc="lower right")
    for sid, col, lbl in (("E2a", c1, "AW_EN = 1"), ("E2b", c2, "AW_EN = 0")):
        s = arrays(logs[sid], "roll")
        ax[1, 0].plot(s["t"] * 1e3, s["w"], color=col, lw=1.4, label=lbl)
        ax[1, 1].plot(s["t"] * 1e3, s["u"], color=col, lw=1.2, label=lbl)
    ax[1, 0].axhline(100, color=cr, lw=1, ls="--")
    ax[1, 0].set_xlim(800, 1600)
    ax[1, 0].set_ylim(-20, 130)
    ax[1, 0].set_title("E2 roll: ω sau khi thoát bão hòa")
    ax[1, 0].set_ylabel("deg/s")
    ax[1, 1].set_xlim(0, 1600)
    ax[1, 1].set_title("E2 roll: u (PWM), nhiễu giảm ở 650 ms")
    ax[1, 1].axvline(650, color=cr, lw=0.8, ls=":")
    for x in (ax[1, 0], ax[1, 1]):
        x.set_xlabel("t (ms)")
        x.legend(frameon=False, loc="lower right")
    for sid, col, lbl in (("E3a", c1, "D_SRC = 1 (phép đo)"), ("E3b", c2, "D_SRC = 0 (sai lệch)")):
        s = arrays(logs[sid], "roll")
        ax[1, 2].plot(s["t"] * 1e3, s["u"], color=col, lw=1.4, label=lbl, drawstyle="steps-post")
    ax[1, 2].set_xlim(30, 120)
    ax[1, 2].set_title("E3 roll: u quanh bước setpoint")
    ax[1, 2].set_xlabel("t (ms)")
    ax[1, 2].legend(frameon=False)
    out = RESULTS / "plots" / ("w10_hil_board.png" if backend == "fpga" else "w9_hil.png")
    out.parent.mkdir(parents=True, exist_ok=True)
    where = {"golden": "Golden Model", "sim": "RTL SoC (ModelSim)", "fpga": "board DE10-Standard"}[backend]
    fig.suptitle(f"HIL vòng kín 1 kHz, plant Iris tham chiếu; PID chạy trên {where}")
    fig.savefig(out, dpi=150)
    fig.savefig(out.with_suffix(".pdf"))
    plt.close(fig)
    return out


def main() -> int:
    if len(sys.argv) > 1 and sys.argv[1] == "compare":
        if len(sys.argv) != 4:
            raise SystemExit("python hil/hil_host.py compare A.csv B.csv")
        return cmd_compare(Path(sys.argv[2]), Path(sys.argv[3]))

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", choices=("golden", "sim", "fpga"), default="golden")
    ap.add_argument("--scenario", nargs="+", default=["all"], help="E1 E2a ... hoặc all")
    ap.add_argument("--steps", type=int, help="cắt mỗi kịch bản còn N bước (thử nhanh)")
    ap.add_argument("--port", help="cổng UART của board, ví dụ COM5")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--timeout", type=float, default=1.0)
    ap.add_argument("--no-run", action="store_true", help="sim: chỉ sinh tb/hil_stim_<id>.hex")
    ap.add_argument("--max-wait", type=int, default=200000, help="sim: chu kỳ tối đa chờ một khung trả lời")
    ap.add_argument("--summary", help="tên file tóm tắt trong results/ (không đuôi), ví dụ w11_hil_golden")
    ap.add_argument("--sim-baud", type=int, default=8,
                    help="sim: chu kỳ/bit, phải khớp HIL_BAUDDIV của tb/firmware.hex (434 = ảnh board 115200)")
    a = ap.parse_args()
    ids = all_ids(a.backend) if "all" in a.scenario else a.scenario

    vsim = None
    if a.backend == "sim" and not a.no_run:
        vsim = shutil.which("vsim")
        if not vsim:
            raise SystemExit("Không thấy vsim trong PATH (hoặc dùng --no-run rồi tự chạy run_tb.do)")
    dev = None
    if a.backend == "fpga":
        if not a.port:
            raise SystemExit("--backend fpga cần --port (ví dụ --port COM5)")
        dev = SerialDevice(a.port, a.baud, a.timeout)

    summary, logs, rc = [], {}, 0
    for sid in ids:
        sc = load_scenario(sid)
        print(f"{sid}: {sc['title']}")
        t0 = time.time()
        if a.backend == "golden":
            log = run_loop(sc, GoldenDevice(), None, a.steps)
        elif a.backend == "fpga":
            try:
                log = run_loop(sc, dev, GoldenDevice(), a.steps)
            except (OSError, TimeoutError) as e:          # mất khung, CRC, ERR, board reset, rút dây
                print(f"  LỖI giao tiếp: {e}")
                summary.append({"scenario": sid, "backend": "fpga", "steps": 0, "mismatch": "", "errors": 1,
                                "first_mismatch": f"giao tiếp: {e}", "cyc_min": "", "cyc_max": "", "cyc_mean": "",
                                "metrics": "{}", "wall_s": round(time.time() - t0, 1)})
                rc = 1
                break
        else:
            rec = RecordingDevice()
            log = run_loop(sc, rec, None, a.steps)
            if a.sim_baud != 8:                               # ảnh board trong ModelSim: không ghi đè kết quả Tuần 9
                log.backend = "simboard"
            stim, tx = TB / f"hil_stim_{sid}.hex", TB / f"hil_tx_{sid}.hex"
            rec.write_stim(stim)
            print(f"  {stim.relative_to(ROOT)}: {len(rec.stim)} mục, {len(log.rows)} bước")
            if a.no_run:
                continue
            run_vsim(sid, stim, tx, vsim, max(a.max_wait, 60 * 10 * a.sim_baud), a.sim_baud)
            sim_check(rec, log, tx)
        path = write_log(log)
        logs[sid] = log.rows
        m = metrics(sc, log.rows)
        cyc = [int(r["cyc"]) for r in log.rows if str(r["cyc"]).strip()]
        ok = log.mismatch == 0 and not log.errors
        rc |= 0 if ok else 1
        row = {"scenario": sid, "backend": log.backend, "steps": len(log.rows),
               "mismatch": log.mismatch if a.backend != "golden" else "",
               "errors": len(log.errors), "first_mismatch": log.first_mismatch,
               "cyc_min": min(cyc) if cyc else "", "cyc_max": max(cyc) if cyc else "",
               "cyc_mean": round(sum(cyc) / len(cyc), 1) if cyc else "",
               "metrics": json.dumps(m, ensure_ascii=False), "wall_s": round(time.time() - t0, 1)}
        summary.append(row)
        print(f"  → {path.relative_to(ROOT)}  ({len(log.rows)} bước, {row['wall_s']} s)")
        if a.backend != "golden":
            print(f"  mismatch {log.mismatch}" + (f", đầu tiên: {log.first_mismatch}" if log.first_mismatch else ""))
        if cyc:
            print(f"  chu kỳ CPU/bước (ghi SP → đọc OUT): min {row['cyc_min']} mean {row['cyc_mean']} max {row['cyc_max']}")
        for e in log.errors[:5]:
            print(f"  LỖI: {e}")
        for k, v in m.items():
            print(f"  {k}: {v}")
    if dev is not None:
        dev.close()
    if not summary:
        return 0

    if a.summary:
        out = RESULTS / f"{a.summary}.csv"
    elif a.backend == "fpga":
        out = RESULTS / "w10_hil_board.csv"
    elif a.backend == "sim" and a.sim_baud != 8:
        out = RESULTS / "w10_hil_sim_board_image.csv"
    else:
        out = RESULTS / f"w9_hil_{a.backend}.csv"
    with open(out, "w", newline="", encoding="utf-8") as f:
        wr = csv.DictWriter(f, fieldnames=list(summary[0].keys()))
        wr.writeheader()
        wr.writerows(summary)
    print(f"→ {out.relative_to(ROOT)}")
    fig = plot_all(logs, a.backend) if not (a.backend == "sim" and a.sim_baud != 8) else None
    if fig:
        print(f"→ {fig.relative_to(ROOT)} (+ .pdf)")

    by = {r["scenario"]: json.loads(r["metrics"]) for r in summary if r["metrics"] != "{}"}
    if "t_exit_ms" in by.get("E2a", {}) and "t_exit_ms" in by.get("E2b", {}):
        on, off = by["E2a"], by["E2b"]
        aw_ok = on["t_exit_ms"] < off["t_exit_ms"] and on["overshoot_pct"] <= off["overshoot_pct"]
        print(f"REQ-06 anti-windup (E2): thoát bão hòa {on['t_exit_ms']} ms (AW bật) so với {off['t_exit_ms']} ms "
              f"(tắt), vọt lố {on['overshoot_pct']} % so với {off['overshoot_pct']} % → {'ĐẠT' if aw_ok else 'KHÔNG ĐẠT'}")
        rc |= 0 if aw_ok else 1
    if "roll" in by.get("E3a", {}) and "roll" in by.get("E3b", {}):
        ka, kb = by["E3a"]["roll"], by["E3b"]["roll"]
        dk_ok = abs(ka["du_step"]) < abs(kb["du_step"]) and not ka["sat_step"]
        print(f"REQ-06 chống D-kick (E3, roll): Δu tại bước setpoint {ka['du_step']} (D_SRC = 1) so với "
              f"{kb['du_step']} (D_SRC = 0), SAT {ka['sat_step']} / {kb['sat_step']} → {'ĐẠT' if dk_ok else 'KHÔNG ĐẠT'}")
        rc |= 0 if dk_ok else 1
    if a.backend != "golden":
        tot = sum(r["mismatch"] or 0 for r in summary)
        err = sum(r["errors"] for r in summary)
        print(f"REQ-07 ({a.backend}): {tot} mismatch, {err} lỗi trên {sum(r['steps'] for r in summary)} bước → "
              f"{'ĐẠT' if tot == 0 and err == 0 else 'KHÔNG ĐẠT'}")
    return rc


if __name__ == "__main__":
    sys.exit(main())
