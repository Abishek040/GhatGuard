#!/usr/bin/env python3
"""
GHATGUARD — Vector SVG Diagram & Schematic Generator
Generates clean, exact, print-ready SVGs in hardware/diagrams/ for:
  1. system_block_diagram.svg      — Two-vehicle blind-curve V2V architecture
  2. vehicle_node_schematic.svg    — Complete Vehicle A/B Pico H wiring schematic
  3. power_charging_schematic.svg  — Li-ion, TP4056, switch & 3.3V ultra-LDO rail
  4. pico_h_pinmap.svg             — Color-coded 40-pin Pico H (RP2040) pinout
  5. algorithm_flowchart.svg       — Uncertainty-aware collision warning flowchart
"""

from __future__ import annotations

from pathlib import Path
from xml.sax.saxutils import escape

ROOT = Path(__file__).resolve().parents[1]
OUT_DIR = ROOT / "hardware" / "diagrams"
OUT_DIR.mkdir(parents=True, exist_ok=True)


def svg_header(w: int, h: int, title: str) -> str:
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
        f'viewBox="0 0 {w} {h}" font-family="DejaVu Sans, Arial, sans-serif">\n'
        f'<title>{escape(title)}</title>\n'
        f'<defs>\n'
        f'  <marker id="arr" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">\n'
        f'    <path d="M 0 1 L 10 5 L 0 9 z" fill="#37474f"/>\n'
        f'  </marker>\n'
        f'  <marker id="arr-rf" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">\n'
        f'    <path d="M 0 1 L 10 5 L 0 9 z" fill="#d84315"/>\n'
        f'  </marker>\n'
        f'</defs>\n'
        f'<rect width="{w}" height="{h}" fill="#ffffff"/>\n'
        f'<rect x="10" y="10" width="{w-20}" height="{h-20}" rx="8" fill="none" stroke="#cfd8dc" stroke-width="1.5"/>\n'
    )


def box(x: float, y: float, w: float, h: float, title: str, lines: list[str] | None = None,
        fill: str = "#f5f7fa", stroke: str = "#37474f", title_bg: str | None = None,
        title_color: str = "#102027", rx: int = 6, title_size: int = 12) -> str:
    s = [f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{fill}" stroke="{stroke}" stroke-width="1.8"/>']
    ty = y + 20
    if title_bg:
        s.append(f'<rect x="{x}" y="{y}" width="{w}" height="26" rx="{rx}" fill="{title_bg}" stroke="{stroke}" stroke-width="1.5"/>')
        s.append(f'<rect x="{x}" y="{y+16}" width="{w}" height="10" fill="{title_bg}"/>')
        s.append(f'<line x1="{x}" y1="{y+26}" x2="{x+w}" y2="{y+26}" stroke="{stroke}" stroke-width="1.2"/>')
        s.append(f'<text x="{x+w/2}" y="{y+17}" text-anchor="middle" font-size="{title_size}" font-weight="bold" fill="{title_color}">{escape(title)}</text>')
        ty = y + 44
    else:
        s.append(f'<text x="{x+w/2}" y="{ty}" text-anchor="middle" font-size="{title_size}" font-weight="bold" fill="{title_color}">{escape(title)}</text>')
        ty += 17
    for ln in (lines or []):
        s.append(f'<text x="{x+w/2}" y="{ty}" text-anchor="middle" font-size="10.5" fill="#263238">{escape(ln)}</text>')
        ty += 14
    return "\n".join(s) + "\n"


def text_line(x: float, y: float, t: str, size: int = 11, color: str = "#263238",
              anchor: str = "start", bold: bool = False) -> str:
    w = "bold" if bold else "normal"
    return f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-size="{size}" font-weight="{w}" fill="{color}">{escape(t)}</text>\n'


def wire(pts: list[tuple[float, float]], color: str = "#37474f", width: float = 1.8,
         dash: str = "", arrow: bool = False, marker: str = "arr") -> str:
    p = " ".join(f"{x},{y}" for x, y in pts)
    da = f' stroke-dasharray="{dash}"' if dash else ""
    ma = f' marker-end="url(#{marker})"' if arrow else ""
    return f'<polyline points="{p}" fill="none" stroke="{color}" stroke-width="{width}"{da}{ma}/>\n'


def footer(w: int, h: int, label: str) -> str:
    return (
        text_line(24, h - 20, "GHATGUARD — Ramco Institute of Technology, Dept. of ECE | Guide: Dr. V. Krishna Meera", 9.5, "#607d8b")
        + text_line(w - 24, h - 20, label, 9.5, "#607d8b", anchor="end")
        + "</svg>\n"
    )


def gen_system_block_diagram() -> None:
    w, h = 1120, 620
    s = svg_header(w, h, "GHATGUARD Two-Vehicle System Block Diagram")
    s += text_line(w / 2, 42, "GHATGUARD — Two-Vehicle Blind Ghat-Curve V2V System Block Diagram", 18, "#0d47a1", "middle", True)
    s += text_line(w / 2, 62, "Cooperative Uncertainty-Aware Collision Warning using RP2040 Pico H & SX1278 LoRa (433 MHz)", 11.5, "#455a64", "middle")

    # Vehicle A container
    s += f'<rect x="30" y="90" width="350" height="475" rx="10" fill="#e3f2fd" fill-opacity="0.45" stroke="#1565c0" stroke-width="2" stroke-dasharray="6,4"/>\n'
    s += text_line(205, 114, "VEHICLE A ON-BOARD NODE (ID = 1, TX Slot 0 ms)", 12, "#0d47a1", "middle", True)
    s += box(125, 250, 160, 100, "Raspberry Pi Pico H", ["RP2040 Dual Cortex-M0+", "133 MHz | 264 KB SRAM", "3.3V Logic | 2 MB Flash", "Collision + Protocol Engine"], "#ffffff", "#1565c0", "#1565c0", "#ffffff")
    s += box(48, 136, 135, 76, "NEO-6M GPS", ["UART1 (GP8/GP9)", "9600 baud NMEA", "Lat, Lon, Speed, HDOP"], "#fff8e1", "#f57f17", "#ffe082")
    s += box(228, 136, 135, 76, "MPU6050 IMU", ["I2C0 (GP4/GP5)", "Addr: 0x68", "Accel & Yaw Rate"], "#f3e5f5", "#6a1b9a", "#e1bee7")
    s += box(228, 392, 135, 82, "RA-02 SX1278", ["SPI0 (GP16-19)", "RST:GP20 DIO0:GP21", "433 MHz + Ant", "STRICT 3.3V ONLY"], "#ffebee", "#c62828", "#ffcdd2")
    s += box(48, 392, 135, 82, "Driver HMI", ["SSD1306 OLED (0x3C)", "LEDs: G/Y/R (GP10-12)", "NPN Buzzer (GP13)", "Buttons (GP14-15)"], "#e8f5e9", "#2e7d32", "#c8e6c9")
    s += box(48, 494, 315, 52, "Power Subsystem (Node A)", ["3.7V Li-ion -> TP4056 -> SW -> VSYS & Ultra-LDO 3.3V (500mA+)"], "#eceff1", "#455a64")

    s += wire([(115, 212), (115, 232), (165, 232), (165, 250)], "#f57f17", 1.8, arrow=True)
    s += wire([(295, 212), (295, 232), (245, 232), (245, 250)], "#6a1b9a", 1.8, arrow=True)
    s += wire([(165, 350), (165, 372), (115, 372), (115, 392)], "#2e7d32", 1.8, arrow=True)
    s += wire([(245, 350), (245, 372), (295, 372), (295, 392)], "#c62828", 1.8, arrow=True)

    # Center: Blind Ghat Curve Illustration
    s += f'<rect x="415" y="130" width="290" height="390" rx="10" fill="#fafafa" stroke="#b0bec5" stroke-width="1.5"/>\n'
    s += text_line(560, 156, "BLIND GHAT-ROAD CURVE", 12, "#bf360c", "middle", True)
    s += text_line(560, 173, "(NLOS Hill / Rock Occlusion)", 10, "#607d8b", "middle")
    # Road arc
    s += '<path d="M 455 480 Q 560 220 665 480" fill="none" stroke="#546e7a" stroke-width="34" stroke-linecap="round"/>\n'
    s += '<path d="M 455 480 Q 560 220 665 480" fill="none" stroke="#ffd54f" stroke-width="2" stroke-dasharray="8,6"/>\n'
    # Conflict zone circle
    s += '<circle cx="560" cy="350" r="30" fill="#ef5350" fill-opacity="0.30" stroke="#c62828" stroke-width="2" stroke-dasharray="4,3"/>\n'
    s += text_line(560, 347, "CONFLICT", 8.5, "#b71c1c", "middle", True)
    s += text_line(560, 358, "ZONE", 8.5, "#b71c1c", "middle", True)
    # Rock / Hill mass blocking visual LOS
    s += '<polygon points="505,465 560,395 615,465" fill="#8d6e63" stroke="#5d4037" stroke-width="1.5"/>\n'
    s += text_line(560, 452, "HILL / ROCK", 8.5, "#ffffff", "middle", True)
    # Vehicle markers on road
    s += '<circle cx="485" cy="432" r="10" fill="#1565c0"/><text x="485" y="436" text-anchor="middle" font-size="9" fill="#fff" font-weight="bold">A</text>\n'
    s += '<circle cx="635" cy="432" r="10" fill="#2e7d32"/><text x="635" y="436" text-anchor="middle" font-size="9" fill="#fff" font-weight="bold">B</text>\n'
    # LoRa RF link across center
    s += wire([(363, 433), (402, 433), (402, 232), (718, 232), (718, 433), (757, 433)], "#d84315", 2.4, "8,5", True, "arr-rf")
    s += f'<rect x="440" y="206" width="240" height="48" rx="6" fill="#fff3e0" stroke="#d84315" stroke-width="1.6"/>\n'
    s += text_line(560, 224, "433 MHz LoRa Peer-to-Peer Link", 11, "#bf360c", "middle", True)
    s += text_line(560, 240, "40 B pkt | CRC16 | SF7 | 125 kHz | ToA 82.2 ms", 9.5, "#4e342e", "middle")
    s += text_line(560, 502, "No Cellular / No RSU Required", 10, "#37474f", "middle", True)

    # Vehicle B container
    s += f'<rect x="740" y="90" width="350" height="475" rx="10" fill="#e8f5e9" fill-opacity="0.45" stroke="#2e7d32" stroke-width="2" stroke-dasharray="6,4"/>\n'
    s += text_line(915, 114, "VEHICLE B ON-BOARD NODE (ID = 2, TX Slot 250 ms)", 12, "#1b5e20", "middle", True)
    s += box(835, 250, 160, 100, "Raspberry Pi Pico H", ["RP2040 Dual Cortex-M0+", "133 MHz | 264 KB SRAM", "3.3V Logic | 2 MB Flash", "Same Reusable Firmware"], "#ffffff", "#2e7d32", "#2e7d32", "#ffffff")
    s += box(758, 136, 135, 76, "NEO-6M GPS", ["UART1 (GP8/GP9)", "9600 baud NMEA", "Lat, Lon, Speed, HDOP"], "#fff8e1", "#f57f17", "#ffe082")
    s += box(938, 136, 135, 76, "MPU6050 IMU", ["I2C0 (GP4/GP5)", "Addr: 0x68", "Accel & Yaw Rate"], "#f3e5f5", "#6a1b9a", "#e1bee7")
    s += box(758, 392, 135, 82, "RA-02 SX1278", ["SPI0 (GP16-19)", "RST:GP20 DIO0:GP21", "433 MHz + Ant", "STRICT 3.3V ONLY"], "#ffebee", "#c62828", "#ffcdd2")
    s += box(938, 392, 135, 82, "Driver HMI", ["SSD1306 OLED (0x3C)", "LEDs: G/Y/R (GP10-12)", "NPN Buzzer (GP13)", "Buttons (GP14-15)"], "#e8f5e9", "#2e7d32", "#c8e6c9")
    s += box(758, 494, 315, 52, "Power Subsystem (Node B)", ["3.7V Li-ion -> TP4056 -> SW -> VSYS & Ultra-LDO 3.3V (500mA+)"], "#eceff1", "#455a64")

    s += wire([(825, 212), (825, 232), (875, 232), (875, 250)], "#f57f17", 1.8, arrow=True)
    s += wire([(1005, 212), (1005, 232), (955, 232), (955, 250)], "#6a1b9a", 1.8, arrow=True)
    s += wire([(875, 350), (875, 372), (825, 372), (825, 392)], "#c62828", 1.8, arrow=True)
    s += wire([(955, 350), (955, 372), (1005, 372), (1005, 392)], "#2e7d32", 1.8, arrow=True)

    s += footer(w, h, "Fig 1: Overall Block Diagram | hardware/diagrams/system_block_diagram.svg")
    (OUT_DIR / "system_block_diagram.svg").write_text(s)


def gen_vehicle_node_schematic() -> None:
    w, h = 1180, 760
    s = svg_header(w, h, "GHATGUARD Complete Vehicle Node Schematic (Vehicle A / B)")
    s += text_line(w / 2, 42, "GHATGUARD — Complete Vehicle Node Wiring Schematic (Identical for A & B)", 17.5, "#0d47a1", "middle", True)
    s += text_line(w / 2, 62, "Verified RP2040 GPIO Pin Mapping | Common GND across all modules | Clean 3.3 V Peripheral Rail", 11, "#455a64", "middle")

    # Central Pico H box
    px, py, pw, ph = 455, 110, 270, 520
    s += box(px, py, pw, ph, "Raspberry Pi Pico H (RP2040)", ["USB CDC Console / Flash", "All GPIOs = 3.3 V Logic"], "#eceff1", "#263238", "#263238", "#ffffff")

    left_pins = [
        (170, "Pin 6  | GP4  (I2C0 SDA)", "#6a1b9a"),
        (205, "Pin 7  | GP5  (I2C0 SCL)", "#6a1b9a"),
        (275, "Pin 11 | GP8  (UART1 TX)", "#ef6c00"),
        (310, "Pin 12 | GP9  (UART1 RX)", "#ef6c00"),
        (380, "Pin 14 | GP10 (LED Green)", "#2e7d32"),
        (415, "Pin 15 | GP11 (LED Yellow)", "#f9a825"),
        (450, "Pin 16 | GP12 (LED Red)", "#c62828"),
        (515, "Pin 17 | GP13 (Buzzer PWM)", "#4e342e"),
        (565, "Pin 19 | GP14 (BTN_MODE)", "#0277bd"),
        (600, "Pin 20 | GP15 (BTN_ACTION)", "#0277bd"),
    ]
    right_pins = [
        (185, "GP16 (SPI0 RX/MISO) | Pin 21", "#c62828"),
        (220, "GP17 (SPI0 CSn)     | Pin 22", "#c62828"),
        (255, "GP18 (SPI0 SCK)     | Pin 24", "#c62828"),
        (290, "GP19 (SPI0 TX/MOSI) | Pin 25", "#c62828"),
        (325, "GP20 (RESET Out)    | Pin 26", "#c62828"),
        (360, "GP21 (DIO0 In)      | Pin 27", "#c62828"),
        (475, "VSYS (1.8-5.5V In)  | Pin 39", "#d84315"),
        (515, "GND                 | Pin 38", "#263238"),
        (555, "3V3(OUT) — DO NOT TIE", "#b71c1c"),
    ]
    for y, lbl, col in left_pins:
        s += f'<circle cx="{px}" cy="{y}" r="4" fill="{col}"/>\n'
        s += text_line(px + 10, y + 4, lbl, 10, "#263238")
    for y, lbl, col in right_pins:
        s += f'<circle cx="{px+pw}" cy="{y}" r="4" fill="{col}"/>\n'
        s += text_line(px + pw - 10, y + 4, lbl, 10, "#263238", "end")

    # Left side modules
    # Shared I2C0: OLED & MPU6050
    s += box(40, 120, 290, 118, "I2C0 Bus (400 kHz, 3.3 V Rail)", [
        "SSD1306 0.96\" OLED  — Addr 0x3C",
        "  VCC->3V3_EXT | GND->GND | SDA->GP4 | SCL->GP5",
        "MPU6050 6-Axis IMU  — Addr 0x68 (AD0=GND)",
        "  VCC->3V3_EXT | GND->GND | SDA->GP4 | SCL->GP5",
        "Note: Add 4.7k pull-ups only if absent on breakouts",
    ], "#f3e5f5", "#6a1b9a", "#e1bee7")
    s += wire([(330, 170), (455, 170)], "#6a1b9a", 2.0)
    s += wire([(330, 205), (455, 205)], "#6a1b9a", 2.0)

    # NEO-6M GPS
    s += box(40, 256, 290, 82, "u-blox NEO-6M GPS (UART1, 9600)", [
        "VCC -> 3V3_EXT (check LDO bypass if 5V board)",
        "GND -> GND | GPS TX -> GP9 | GPS RX -> GP8",
        "Logic: 3.3 V direct (no divider needed at 3.3 V)",
    ], "#fff8e1", "#ef6c00", "#ffe082")
    s += wire([(330, 275), (455, 275)], "#ef6c00", 2.0)
    s += wire([(330, 310), (455, 310)], "#ef6c00", 2.0)

    # LEDs
    s += box(40, 356, 290, 112, "Warning LEDs (Active HIGH)", [
        "GP10 --[ 330 ohm ]--> Green LED  --> GND (SAFE)",
        "GP11 --[ 330 ohm ]--> Yellow LED --> GND (CAUTION)",
        "GP12 --[ 330 ohm ]--> Red LED    --> GND (DANGER)",
        "Current ~4 mA/LED (safe for RP2040 12 mA max)",
    ], "#e8f5e9", "#2e7d32", "#c8e6c9")
    s += wire([(330, 380), (455, 380)], "#2e7d32", 2.0)
    s += wire([(330, 415), (455, 415)], "#f9a825", 2.0)
    s += wire([(330, 450), (455, 450)], "#c62828", 2.0)

    # Buzzer NPN Driver
    s += box(40, 484, 290, 62, "Active Buzzer + NPN Driver (2N2222 / BC547)", [
        "GP13 --[ 1 k ]--> Base (+ 10 k pull-down to GND)",
        "VBAT_SW -> Buzzer(+) | Buzzer(-) -> C | E -> GND",
    ], "#efebe9", "#4e342e", "#d7ccc8")
    s += wire([(330, 515), (455, 515)], "#4e342e", 2.0)

    # Buttons
    s += box(40, 560, 290, 62, "Push Buttons (Active LOW, Internal Pull-Up)", [
        "GP14 -> BTN_MODE   -> GND (Short=HW/SIM, Long=Scen)",
        "GP15 -> BTN_ACTION -> GND (Short=Mute,   Long=Reset)",
    ], "#e1f5fe", "#0277bd", "#b3e5fc")
    s += wire([(330, 565), (455, 565)], "#0277bd", 2.0)
    s += wire([(330, 600), (455, 600)], "#0277bd", 2.0)

    # Right side modules
    s += box(825, 130, 315, 252, "Ai-Thinker RA-02 (SX1278, 433 MHz)", [
        "MISO (Pin 10)  <->  GP16 (SPI0 RX)",
        "NSS  (Pin 15)  <->  GP17 (SPI0 CSn)",
        "SCK  (Pin 12)  <->  GP18 (SPI0 SCK)",
        "MOSI (Pin 11)  <->  GP19 (SPI0 TX)",
        "RST  (Pin 4)   <->  GP20 (Reset, active LOW)",
        "DIO0 (Pin 5)   <->  GP21 (TxDone / RxDone)",
        "VCC  (Pin 3)   <--  3V3_EXT (MAX 3.7 V!)",
        "GND  (1,2,9,16)<--  Common GND",
        "ANT  (IPEX/pad)<--  433 MHz Antenna REQUIRED!",
        "Decoupling: 100 uF + 100 nF right at VCC/GND",
    ], "#ffebee", "#c62828", "#ffcdd2")
    for y in [185, 220, 255, 290, 325, 360]:
        s += wire([(px + pw, y), (825, y)], "#c62828", 2.0)

    s += box(825, 425, 315, 150, "Power & Regulation Block (See Power Diagram)", [
        "3.7 V Li-ion -> TP4056 -> ON/OFF Switch (VBAT_SW)",
        "VBAT_SW -> Pico Pin 39 (VSYS) via Schottky",
        "VBAT_SW -> External Ultra-LDO 3.3V (>= 500 mA)",
        "  e.g. AP2112K-3.3 / MIC5219-3.3 (dropout < 0.3V)",
        "3V3_EXT feeds: RA-02, NEO-6M, MPU6050, OLED",
        "CRITICAL: Do NOT tie 3V3_EXT to Pico 3V3(OUT)!",
    ], "#fff3e0", "#d84315", "#ffe0b2")
    s += wire([(px + pw, 475), (825, 475)], "#d84315", 2.2)
    s += wire([(px + pw, 515), (825, 515)], "#263238", 2.2)
    s += text_line(775, 549, "X (open)", 10, "#b71c1c", "middle", True)

    # Bottom caution banner
    s += f'<rect x="40" y="654" width="1100" height="58" rx="6" fill="#ffebee" stroke="#c62828" stroke-width="1.6"/>\n'
    s += text_line(w / 2, 677, "SAFETY CHECKLIST BEFORE POWER-ON", 11.5, "#b71c1c", "middle", True)
    s += text_line(w / 2, 697, "1) Attach 433 MHz antenna to RA-02 before TX.   2) NEVER feed 5 V (VBUS) to RA-02.   3) Verify 3.30 V ±5% with multimeter before inserting modules.   4) Keep all GNDs common.", 10, "#3e2723", "middle")

    s += footer(w, h, "Fig 2: Vehicle Node Schematic | hardware/diagrams/vehicle_node_schematic.svg")
    (OUT_DIR / "vehicle_node_schematic.svg").write_text(s)


def gen_power_charging_schematic() -> None:
    w, h = 1080, 520
    s = svg_header(w, h, "GHATGUARD Battery, TP4056 Charging & 3.3V Regulator Circuit")
    s += text_line(w / 2, 42, "GHATGUARD — Battery, TP4056 Protected Charging & 3.3 V Regulation", 17, "#0d47a1", "middle", True)
    s += text_line(w / 2, 62, "Safe Single-Cell 3.7 V Li-ion/LiPo Power Architecture (Peak Current Budget ~275 mA, Rated >= 600 mA)", 11, "#455a64", "middle")

    s += box(35, 145, 160, 110, "3.7 V Li-ion / LiPo", ["Protected Cell", "Nominal 3.7 V", "(3.0–4.2 V range)", "Capacity >= 1500 mAh"], "#e8f5e9", "#2e7d32", "#c8e6c9")
    s += box(245, 125, 200, 150, "TP4056 Module", ["with DW01A + FS8205A", "USB-C / Micro 5V In", "B+ / B- -> Battery", "OUT+ / OUT- -> Load", "1 A max (set Rprog", "for <= 0.5C if small)"], "#fff8e1", "#ef6c00", "#ffe082")
    s += box(495, 160, 120, 80, "ON / OFF SW", ["SPDT / SPST", "Rated >= 1 A", "Isolates load", "while charging"], "#eceff1", "#37474f", "#cfd8dc")
    s += box(675, 95, 360, 110, "Path 1: Pico H Power Input", ["Schottky Diode (1N5819 / SS14) -> Pin 39 (VSYS)", "VSYS accepts 1.8 V to 5.5 V safely", "Pico onboard RT6150B powers RP2040 ONLY", "USB-C/Micro safe while diode prevents backfeed!"], "#e3f2fd", "#1565c0", "#bbdefb")
    s += box(675, 235, 360, 145, "Path 2: External Ultra-LDO 3.3 V Rail", ["Recommended: AP2112K-3.3 / MIC5219-3.3 (600 mA)", "  (Avoid AMS1117-3.3: dropout ~1.1 V > Li-ion headroom!)", "Cin = 10 uF ceramic  |  Cout = 100 uF + 100 nF", "Powers: RA-02 (120 mA TX) + NEO-6M (67 mA) +", "        OLED (20 mA) + MPU6050 (4 mA)", "NEVER tie 3V3_EXT to Pico 3V3(OUT) Pin 36!"], "#ffebee", "#c62828", "#ffcdd2")
    s += box(675, 400, 360, 62, "Path 3: Active Buzzer Supply", ["VBAT_SW -> Buzzer(+) | Buzzer(-) -> NPN (2N2222) -> GND", "Keeps noisy switching current off clean 3.3 V RF rail"], "#efebe9", "#4e342e", "#d7ccc8")

    # Connections
    s += wire([(195, 180), (245, 180)], "#d84315", 2.4)
    s += text_line(220, 173, "B+", 9.5, "#d84315", "middle", True)
    s += wire([(195, 225), (245, 225)], "#263238", 2.4)
    s += text_line(220, 218, "B-", 9.5, "#263238", "middle", True)

    s += wire([(445, 185), (495, 185)], "#d84315", 2.4)
    s += text_line(470, 178, "OUT+", 9, "#d84315", "middle", True)
    s += wire([(445, 235), (470, 235), (470, 445), (675, 445)], "#263238", 2.2)
    s += text_line(540, 438, "COMMON GROUND (OUT- / GND)", 9.5, "#263238", "middle", True)

    s += wire([(615, 185), (645, 185), (645, 145), (675, 145)], "#d84315", 2.4, arrow=True)
    s += wire([(645, 185), (645, 300), (675, 300)], "#d84315", 2.4, arrow=True)
    s += wire([(645, 300), (645, 425), (675, 425)], "#d84315", 2.2, arrow=True)

    # Charging note
    s += f'<rect x="35" y="315" width="580" height="145" rx="6" fill="#fff3e0" stroke="#ef6c00" stroke-width="1.5"/>\n'
    s += text_line(325, 340, "CHARGING & BATTERY SAFETY RULES", 11.5, "#e65100", "middle", True)
    rules = [
        "1. Turn ON/OFF switch OFF while charging (TP4056 does NOT have true load-sharing).",
        "2. Verify battery polarity (+/-) BEFORE plugging into B+/B-. Reverse polarity destroys TP4056.",
        "3. Use ONLY protected Li-ion/LiPo cells with built-in PCM; never charge unattended on flammable surfaces.",
        "4. Why not AMS1117-3.3? At 3.7 V nominal battery, AMS1117 drops out (~1.1 V) giving only ~2.6 V!",
        "   Use an ultra-LDO (<=0.3 V dropout) or buck-boost 3.3 V module rated >= 500 mA.",
        "5. Check Peak Current Budget: Pico 45 mA + RA-02 120 mA + NEO-6M 67 mA + OLED 20 mA +",
        "   MPU6050 4 mA + Buzzer 30 mA + LED 10 mA ≈ 296 mA (600 mA+ regulator gives 2x headroom).",
    ]
    ry = 360
    for r in rules:
        s += text_line(50, ry, r, 9.7, "#3e2723")
        ry += 15

    s += footer(w, h, "Fig 3: Power & Charging Schematic | hardware/diagrams/power_charging_schematic.svg")
    (OUT_DIR / "power_charging_schematic.svg").write_text(s)


def gen_pico_pinmap() -> None:
    w, h = 920, 740
    s = svg_header(w, h, "Raspberry Pi Pico H (RP2040) Verified Pin Mapping")
    s += text_line(w / 2, 42, "Raspberry Pi Pico H (RP2040) — GHATGUARD 40-Pin Map", 17.5, "#0d47a1", "middle", True)
    s += text_line(w / 2, 62, "Original RP2040 Pico H (NOT Pico 2 / RP2350) | All GPIOs strictly 3.3 V", 11, "#455a64", "middle")

    bx, by, bw, bh = 370, 95, 180, 560
    s += f'<rect x="{bx}" y="{by}" width="{bw}" height="{bh}" rx="10" fill="#1b5e20" stroke="#0d3b13" stroke-width="2.2"/>\n'
    s += f'<rect x="{bx+55}" y="{by-4}" width="70" height="24" rx="4" fill="#cfd8dc" stroke="#546e7a" stroke-width="1.5"/>\n'
    s += text_line(bx + 90, by + 12, "USB", 9, "#263238", "middle", True)
    s += f'<rect x="{bx+52}" y="{by+185}" width="76" height="76" rx="4" fill="#263238" stroke="#90a4ae" stroke-width="1.2"/>\n'
    s += text_line(bx + 90, by + 220, "RP2040", 11, "#ffffff", "middle", True)
    s += text_line(bx + 90, by + 236, "Arm M0+", 9, "#b0bec5", "middle")

    left = [
        (1, "GP0",  "Spare",               "#eceff1"),
        (2, "GP1",  "Spare",               "#eceff1"),
        (3, "GND",  "Common GND",          "#cfd8dc"),
        (4, "GP2",  "Spare",               "#eceff1"),
        (5, "GP3",  "Spare",               "#eceff1"),
        (6, "GP4",  "I2C0 SDA (IMU+OLED)", "#e1bee7"),
        (7, "GP5",  "I2C0 SCL (IMU+OLED)", "#e1bee7"),
        (8, "GND",  "Common GND",          "#cfd8dc"),
        (9, "GP6",  "Spare",               "#eceff1"),
        (10, "GP7", "Spare",               "#eceff1"),
        (11, "GP8", "UART1 TX -> GPS RX",  "#ffe082"),
        (12, "GP9", "UART1 RX <- GPS TX",  "#ffe082"),
        (13, "GND", "Common GND",          "#cfd8dc"),
        (14, "GP10","Green LED (SAFE)",    "#c8e6c9"),
        (15, "GP11","Yellow LED (CAUTION)","#fff59d"),
        (16, "GP12","Red LED (DANGER)",    "#ffcdd2"),
        (17, "GP13","Buzzer (NPN Driver)", "#d7ccc8"),
        (18, "GND", "Common GND",          "#cfd8dc"),
        (19, "GP14","BTN_MODE (HW/SIM)",   "#b3e5fc"),
        (20, "GP15","BTN_ACTION (Mute)",   "#b3e5fc"),
    ]
    right = [
        (40, "VBUS",    "USB 5V (DO NOT USE RF)", "#ffebee"),
        (39, "VSYS",    "VBAT_SW via Schottky",   "#ffe0b2"),
        (38, "GND",     "Common GND",             "#cfd8dc"),
        (37, "3V3_EN",  "Spare (leave floating)", "#eceff1"),
        (36, "3V3(OUT)","DO NOT tie to ext 3.3V", "#ffebee"),
        (35, "ADC_VREF","Spare",                  "#eceff1"),
        (34, "GP28",    "Spare (ADC2)",           "#eceff1"),
        (33, "AGND",    "GND",                    "#cfd8dc"),
        (32, "GP27",    "Spare (ADC1)",           "#eceff1"),
        (31, "GP26",    "Spare (ADC0)",           "#eceff1"),
        (30, "RUN",     "External Reset (opt)",   "#eceff1"),
        (29, "GP22",    "Spare",                  "#eceff1"),
        (28, "GND",     "Common GND",             "#cfd8dc"),
        (27, "GP21",    "LoRa DIO0 (IRQ/Done)",   "#ffcdd2"),
        (26, "GP20",    "LoRa RESET (active LO)", "#ffcdd2"),
        (25, "GP19",    "SPI0 MOSI -> RA-02",     "#ffcdd2"),
        (24, "GP18",    "SPI0 SCK  -> RA-02",     "#ffcdd2"),
        (23, "GND",     "Common GND",             "#cfd8dc"),
        (22, "GP17",    "SPI0 CS   -> RA-02 NSS", "#ffcdd2"),
        (21, "GP16",    "SPI0 MISO <- RA-02",     "#ffcdd2"),
    ]

    for i, (pin, name, desc, bg) in enumerate(left):
        y = by + 40 + i * 26
        s += f'<rect x="35" y="{y-10}" width="250" height="20" rx="4" fill="{bg}" stroke="#78909c" stroke-width="1"/>\n'
        s += text_line(45, y + 4, desc, 9.8, "#263238")
        s += f'<rect x="290" y="{y-10}" width="66" height="20" rx="3" fill="#263238"/>\n'
        s += text_line(323, y + 4, f"{pin:2d} {name}", 9.5, "#ffffff", "middle", True)
        s += wire([(356, y), (bx, y)], "#455a64", 1.5)
        s += f'<circle cx="{bx+10}" cy="{y}" r="3.5" fill="#ffd54f"/>\n'

    for i, (pin, name, desc, bg) in enumerate(right):
        y = by + 40 + i * 26
        s += f'<circle cx="{bx+bw-10}" cy="{y}" r="3.5" fill="#ffd54f"/>\n'
        s += wire([(bx + bw, y), (564, y)], "#455a64", 1.5)
        s += f'<rect x="564" y="{y-10}" width="76" height="20" rx="3" fill="#263238"/>\n'
        s += text_line(602, y + 4, f"{name} {pin:2d}", 9.0, "#ffffff", "middle", True)
        s += f'<rect x="646" y="{y-10}" width="240" height="20" rx="4" fill="{bg}" stroke="#78909c" stroke-width="1"/>\n'
        s += text_line(656, y + 4, desc, 9.8, "#263238")

    s += footer(w, h, "Fig 4: RP2040 Pico H Pinout | hardware/diagrams/pico_h_pinmap.svg")
    (OUT_DIR / "pico_h_pinmap.svg").write_text(s)


def gen_algorithm_flowchart() -> None:
    w, h = 920, 740
    s = svg_header(w, h, "GHATGUARD Uncertainty-Aware Collision Warning Flowchart")
    s += text_line(w / 2, 42, "GHATGUARD — Uncertainty-Aware Adaptive Collision Warning Flowchart", 16.5, "#0d47a1", "middle", True)

    cx = 360
    s += box(cx - 140, 74, 280, 44, "Read Sensors & RX Peer Packet", ["GPS UART1, IMU I2C0, LoRa SPI0 (CRC16)"], "#e3f2fd", "#1565c0")
    s += wire([(cx, 118), (cx, 146)], arrow=True)

    s += box(cx - 155, 146, 310, 56, "Gate 1: Validity & Freshness Check", ["Peer exists? Age <= 3.0s? Ego/Peer GPS valid?", "Both route projections valid?"], "#fff8e1", "#ef6c00")
    s += wire([(cx + 155, 174), (665, 174)], "#ef6c00", 1.8, arrow=True)
    s += text_line(585, 166, "NO", 10, "#bf360c", "middle", True)
    s += box(665, 144, 215, 62, "FAIL-SAFE: CAUTION", ["NEVER return SAFE on", "missing/stale/invalid data!"], "#fff3e0", "#e65100", "#ffe0b2")

    s += wire([(cx, 202), (cx, 232)], arrow=True)
    s += text_line(cx + 16, 222, "YES", 10, "#2e7d32", "start", True)

    s += box(cx - 170, 232, 340, 72, "Gate 2: Compute Arrival-Time Intervals", [
        "r_i = sigma_pos + L/2 + W/2 + (age + delay) * v_i",
        "v_min/max = v_i -/+ sigma_v  (IMU hard brake expands)",
        "t_i,low = max(0, d_i - r_i) / v_max   |   t_i,high = (d_i + r_i) / v_min",
    ], "#f3e5f5", "#6a1b9a")
    s += wire([(cx, 304), (cx, 334)], arrow=True)

    s += box(cx - 155, 334, 310, 56, "Gate 3 & 4: Departed / Same-Dir Check", ["Past conflict zone OR not both approaching?", "(and uncertainty <= 15 m, packet fresh)"], "#e8f5e9", "#2e7d32")
    s += wire([(cx + 155, 362), (665, 362)], "#2e7d32", 1.8, arrow=True)
    s += text_line(585, 354, "YES", 10, "#2e7d32", "middle", True)
    s += box(665, 334, 215, 56, "SAFE (Cleared)", ["No conflicting path", "Rejects hairpin false alarms"], "#e8f5e9", "#2e7d32", "#c8e6c9")

    s += wire([(cx, 390), (cx, 420)], arrow=True)
    s += text_line(cx + 16, 410, "NO", 10, "#455a64", "start", True)

    s += box(cx - 170, 420, 340, 66, "Gate 5: Interval Overlap & Adaptive Stop", [
        "overlap = min(tA_hi, tB_hi) - max(tA_lo, tB_lo)",
        "t_stop = t_react + v_ego/(2*a_brake) + delay",
    ], "#e1f5fe", "#0277bd")

    # Three output branches
    s += wire([(cx - 105, 486), (cx - 105, 514), (160, 514), (160, 538)], "#c62828", 1.8, arrow=True)
    s += wire([(cx, 486), (cx, 538)], "#ef6c00", 1.8, arrow=True)
    s += wire([(cx + 105, 486), (cx + 105, 514), (560, 514), (560, 538)], "#2e7d32", 1.8, arrow=True)

    s += box(45, 538, 230, 74, "DANGER", ["Intervals overlap in T_H", "Red strobe + urgent beep", "Auto-unmutes buzzer"], "#ffebee", "#c62828", "#ffcdd2")
    s += box(295, 538, 230, 74, "CAUTION", ["Gap <= 2.5s OR stale data", "OR HDOP unc > 15m OR hazard", "Yellow LED + slow chirp"], "#fff8e1", "#ef6c00", "#ffe082")
    s += box(545, 538, 230, 74, "SAFE", ["No overlap, gap > 2.5s", "Fresh & valid on both nodes", "Green LED, silent buzzer"], "#e8f5e9", "#2e7d32", "#c8e6c9")

    s += wire([(160, 612), (160, 646), (410, 646)], "#455a64", 1.5)
    s += wire([(410, 612), (410, 646)], "#455a64", 1.5)
    s += wire([(660, 612), (660, 646), (410, 646)], "#455a64", 1.5)
    s += wire([(410, 646), (410, 662)], "#455a64", 1.5, arrow=True)
    s += box(190, 662, 440, 38, "Hysteresis Hold (1.2 s) -> OLED + LED + Buzzer + CSV Log", None, "#eceff1", "#37474f")

    s += footer(w, h, "Fig 5: Algorithm Flowchart | hardware/diagrams/algorithm_flowchart.svg")
    (OUT_DIR / "algorithm_flowchart.svg").write_text(s)


def main() -> None:
    gen_system_block_diagram()
    gen_vehicle_node_schematic()
    gen_power_charging_schematic()
    gen_pico_pinmap()
    gen_algorithm_flowchart()
    for p in sorted(OUT_DIR.glob("*.svg")):
        print(f"[SVG] {p.name} ({p.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
