"""docs/figures/soc_block_svg.py -> soc_block.svg; PDF: rsvg-convert -f pdf -o soc_block.pdf soc_block.svg
(hoặc mở SVG bằng Inkscape/trình duyệt rồi in ra PDF).
Sơ đồ khối PID-UAV-SoC, memory map theo docs/spec.md mục 1.1."""
W, H = 1230, 640
F = "DejaVu Sans, Arial, sans-serif"
out = []
def rect(x, y, w, h, fill="#ffffff", stroke="#444", sw=1.2, rx=8, dash=None):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{d}/>')
def text(x, y, s, size=12, weight="normal", anchor="middle", fill="#111"):
    out.append(f'<text x="{x}" y="{y}" font-family="{F}" font-size="{size}" font-weight="{weight}" text-anchor="{anchor}" fill="{fill}">{s}</text>')
def box(x, y, w, h, lines, **kw):
    rect(x, y, w, h, **kw)
    n = len(lines); cy = y + h / 2 - (n - 1) * 8 + 4
    for i, (s, size, wt) in enumerate(lines):
        text(x + w / 2, cy + i * 16, s, size, wt)
def line(pts, color="#555", sw=1.4, dash=None, a1=False, a2=True):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    m = (' marker-start="url(#a)"' if a1 else "") + (' marker-end="url(#a)"' if a2 else "")
    p = " ".join(f"{x},{y}" for x, y in pts)
    out.append(f'<polyline points="{p}" fill="none" stroke="{color}" stroke-width="{sw}"{d}{m}/>')

# khung board và soc_top
rect(15, 15, 990, 610, fill="#ffffff", stroke="#999", rx=12)
text(30, 36, "Terasic DE10-Standard · Cyclone V 5CSXFC6D6F31C6", 12, "normal", "start", "#444")
rect(150, 50, 665, 560, fill="#f5f7fa", stroke="#6a7f99", rx=12)
text(165, 70, "soc_top  (rtl/soc_top.v)", 12, "bold", "start", "#34495e")

# vào board
box(30, 245, 100, 44, [("CLOCK_50", 11, "normal"), ("50 MHz", 10, "normal")], fill="#eeeeee", rx=4)
box(30, 305, 100, 44, [("KEY[0]", 11, "normal"), ("reset (rst_n)", 10, "normal")], fill="#eeeeee", rx=4)
line([(130, 267), (180, 267)], color="#999", dash="4,3")
line([(130, 327), (180, 327)], color="#999", dash="4,3")

# lõi
box(180, 235, 210, 120, [("RV32I core  (rtl/core)", 13, "bold"), ("5 tầng IF · ID · EX · MEM · WB", 11, "normal"),
                         ("forwarding, load-use stall", 11, "normal"), ("không M, không Zicsr, không ngắt", 10, "normal")],
    fill="#dfe9f5", stroke="#4a6a8f")

# bus dữ liệu
BX = 470
out.append(f'<line x1="{BX}" y1="118" x2="{BX}" y2="575" stroke="#2c3e50" stroke-width="5" stroke-linecap="round"/>')
line([(390, 300), (BX - 4, 300)], sw=2, a1=True)
text(430, 290, "MEM stage", 10, "normal", "middle", "#333")
text(BX, 594, "Data bus · address decoder", 11, "bold", "middle", "#2c3e50")
text(285, 374, "Tín hiệu bus", 10, "bold", "middle", "#333")
for i, s in enumerate(["addr · wdata · wstrb · we · re", "rdata registered (+1 chu kỳ)", "ready = 0 → stall MEM stage"]):
    text(285, 390 + i * 15, s, 10, "normal", "middle", "#333")

# ngoại vi theo thứ tự địa chỉ
PX, PW = 530, 265
per = [
    (80,  62, [("IMEM  16 KB (M10K)", 12, "bold"), ("0x0000_0000 · cổng I: fetch · cổng D: .rodata", 9.5, "normal")], {}),
    (160, 50, [("DMEM  16 KB (M10K)", 12, "bold"), ("0x0001_0000 · .data .bss stack", 9.5, "normal")], {}),
    (226, 96, [("PID Engine", 13, "bold"), ("0x0002_0000 · 256 B", 10.5, "normal"), ("pid_mmio + FSM + state 3 kênh", 10.5, "normal"),
               ("1 bộ nhân 32×32 dùng chung (DSP)", 10.5, "normal"), ("Q16.16 / Q1.31 · RTL Tuần 5–8", 9.5, "normal")],
     dict(fill="#fde8cf", stroke="#c47a1c", sw=2.2)),
    (338, 48, [("UART", 12, "bold"), ("0x0002_0100 · 115 200 baud", 9.5, "normal")], {}),
    (400, 48, [("GPIO", 12, "bold"), ("0x0002_0140 · 10 ra / 10 vào", 9.5, "normal")], {}),
    (462, 48, [("CYC_CNT", 12, "bold"), ("0x0002_0150 · bộ đếm 64 bit", 9.5, "normal")], {}),
    (524, 48, [("I2C master", 12, "bold"), ("kế hoạch Tuần 11", 9.5, "normal")], dict(dash="5,4")),
]
centers = {}
for y, h, lines_, kw in per:
    box(PX, y, PW, h, lines_, **kw)
    cy = y + h / 2
    if "IMEM" in lines_[0][0]:
        cy = y + h - 14
    centers[lines_[0][0].split()[0]] = cy
    pid = "PID" in lines_[0][0]
    line([(BX + 3, cy), (PX - 2, cy)], color="#c47a1c" if pid else "#555", sw=2.2 if pid else 1.4, a1=True,
         dash="5,4" if "I2C" in lines_[0][0] else None)

# đường fetch lệnh (cổng I của IMEM)
line([(285, 235), (285, 94), (PX - 2, 94)], sw=1.6)
text(300, 86, "instruction fetch (cổng I)", 10, "normal", "start", "#333")

# ngoài board
EX, EW = 1045, 160
box(845, centers["GPIO"] - 22, 145, 44, [("LEDR[9:0] / SW[9:0]", 10.5, "normal")], fill="#eeeeee", rx=4)
line([(PX + PW, centers["GPIO"]), (845, centers["GPIO"])], a1=True)
box(EX, centers["UART"] - 26, EW, 52, [("PC host", 12, "bold"), ("hil_host.py · log", 10, "normal")], fill="#eeeeee", rx=4)
line([(PX + PW, centers["UART"]), (EX, centers["UART"])], a1=True)
text(930, centers["UART"] - 8, "UART TX/RX (HIL)", 9.5, "normal", "middle", "#333")
box(EX, centers["I2C"] - 26, EW, 52, [("MPU-6050", 12, "bold"), ("gyro ±2000 dps", 10, "normal")], fill="#eeeeee", rx=4, dash="5,4")
line([(PX + PW, centers["I2C"]), (EX, centers["I2C"])], a1=True, dash="5,4")

# chú thích
rect(1045, 60, 160, 92, fill="#ffffff", stroke="#bbb", rx=6)
text(1055, 80, "Chú thích", 11, "bold", "start")
rect(1055, 90, 22, 14, fill="#fde8cf", stroke="#c47a1c", sw=2, rx=3); text(1085, 101, "khối của đề tài", 10, "normal", "start")
rect(1055, 112, 22, 14, fill="#ffffff", stroke="#444", rx=3); text(1085, 123, "đã có", 10, "normal", "start")
rect(1055, 134, 22, 14, fill="#ffffff", stroke="#444", rx=3, dash="4,3"); text(1085, 145, "kế hoạch", 10, "normal", "start")

svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">'
       '<defs><marker id="a" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
       '<path d="M0,0 L10,5 L0,10 z" fill="#555"/></marker></defs>'
       f'<rect width="{W}" height="{H}" fill="#ffffff"/>' + "".join(out) + "</svg>")
open("soc_block.svg", "w", encoding="utf-8").write(svg)
