#!/usr/bin/env python3
"""
GHATGUARD — USB CDC Serial Telemetry Logger & Interactive Console
Connects to Raspberry Pi Pico H (/dev/ttyACM0 or /dev/ttyACM1), prints human
status messages, writes every DATA,... CSV row directly into logs/, and lets
you type live firmware commands (e.g., 'mode sim', 'scen 2', 'status', 'mute').

Usage:
    python3 tools/serial_logger.py --port /dev/ttyACM0 --label node_a
"""

from __future__ import annotations

import argparse
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

try:
    import serial
except ImportError:
    print("ERROR: pyserial not installed. Run: .venv/bin/pip install pyserial")
    sys.exit(1)

ROOT = Path(__file__).resolve().parents[1]
LOGS_DIR = ROOT / "logs"
LOGS_DIR.mkdir(parents=True, exist_ok=True)


def reader_loop(ser: serial.Serial, csv_file, stop_evt: threading.Event) -> None:
    header_written = False
    while not stop_evt.is_set():
        try:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if line.startswith("DATA,"):
                payload = line[5:]
                if payload.startswith("t_ms,"):
                    if not header_written:
                        csv_file.write(payload + "\n")
                        csv_file.flush()
                        header_written = True
                else:
                    csv_file.write(payload + "\n")
                    csv_file.flush()
                print(f"[CSV] {payload}")
            elif line:
                print(line)
        except serial.SerialException as e:
            print(f"[WARN] Serial error: {e}")
            break


def main() -> None:
    ap = argparse.ArgumentParser(description="GHATGUARD Pico H USB Serial CSV Logger")
    ap.add_argument("--port", default="/dev/ttyACM0", help="Serial device path")
    ap.add_argument("--baud", type=int, default=115200, help="Baud rate (ignored for USB CDC)")
    ap.add_argument("--label", default="node", help="Log filename prefix (e.g. vehicle_a)")
    args = ap.parse_args()

    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = LOGS_DIR / f"{args.label}_{ts}.csv"
    print(f"Opening {args.port} -> logging CSV rows to {out_path}")
    print("Type firmware commands ('help', 'status', 'mode sim', 'scen 0', Ctrl+C to quit).")

    with serial.Serial(args.port, args.baud, timeout=0.5) as ser, out_path.open("w") as csv_f:
        stop_evt = threading.Event()
        t = threading.Thread(target=reader_loop, args=(ser, csv_f, stop_evt), daemon=True)
        t.start()
        try:
            while True:
                cmd = sys.stdin.readline()
                if not cmd:
                    time.sleep(0.1)
                    continue
                ser.write(cmd.encode("utf-8"))
        except KeyboardInterrupt:
            print("\nClosing logger...")
        finally:
            stop_evt.set()
            t.join(timeout=1.0)


if __name__ == "__main__":
    main()
