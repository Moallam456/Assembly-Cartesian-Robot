#!/usr/bin/env python3
"""
Serial logger for ESP32 homing data.

- Captures streaming rows: dt_ms,delta_pulses -> motion_log.csv
- Captures final resolution line: RES_PPMM,<value> -> resolution.csv

Usage:
  python serial_log_to_csv.py -p COM5 -b 115200 -o motion_log.csv -r resolution.csv

On Windows, list ports with:
  python -m serial.tools.list_ports
"""
import argparse
import csv
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports


def find_default_port():
    ports = list(list_ports.comports())
    if not ports:
        return None
    # Heuristic: pick the first USB/ACM/CH340
    for p in ports:
        if any(tag in (p.description or '').lower() for tag in ("usb", "uart", "ch340", "cp210", "silabs", "esp32")):
            return p.device
    return ports[0].device


def open_serial(port: str, baud: int) -> serial.Serial:
    try:
        ser = serial.Serial(port=port, baudrate=baud, timeout=1)
        # Give the board a moment after opening
        time.sleep(0.3)
        # Clear any partial line
        ser.reset_input_buffer()
        return ser
    except serial.SerialException as e:
        print(f"Error opening serial port {port}: {e}")
        sys.exit(2)


def main():
    ap = argparse.ArgumentParser(description="Capture ESP32 homing CSV to files")
    ap.add_argument('-p', '--port', default=find_default_port(), help='Serial port (e.g., COM5). Default: auto-detect')
    ap.add_argument('-b', '--baud', type=int, default=115200, help='Baud rate (default: 115200)')
    ap.add_argument('-o', '--output', default='motion_log.csv', help='CSV file for dt_ms,delta_pulses (default: motion_log.csv)')
    ap.add_argument('-r', '--resolution-out', default='resolution.csv', help='CSV file for final resolution (default: resolution.csv)')
    ap.add_argument('--show', action='store_true', help='Echo lines to console while logging')
    ap.add_argument('--max-seconds', type=float, default=0.0, help='Stop after N seconds (0 = run until serial closes)')
    args = ap.parse_args()

    if not args.port:
        print("No serial ports found. Plug in the ESP32 or specify --port.")
        sys.exit(1)

    motion_path = Path(args.output)
    res_path = Path(args.resolution_out)

    ser = open_serial(args.port, args.baud)

    start_time = time.time()
    motion_file = motion_path.open('w', newline='')
    motion_writer = csv.writer(motion_file)
    motion_writer.writerow(['dt_ms', 'delta_pulses'])
    motion_file.flush()

    res_value = None

    print(f"Logging from {args.port} @ {args.baud} ... Press Ctrl+C to stop.")

    try:
        while True:
            if args.max_seconds and (time.time() - start_time) >= args.max_seconds:
                print("Max time reached; stopping.")
                break

            raw = ser.readline()
            if not raw:
                continue
            try:
                line = raw.decode('utf-8', errors='ignore').strip()
            except Exception:
                continue

            if args.show and line:
                print(line)

            if not line:
                continue

            # Parse resolution line: RES_PPMM,<value>
            if line.startswith('RES_PPMM'):
                parts = [x.strip() for x in line.split(',')]
                if len(parts) == 2:
                    try:
                        res_value = float(parts[1])
                    except ValueError:
                        pass
                continue

            # Parse motion rows: either header or dt_ms,delta_pulses
            if line.lower().startswith('dt_ms,'):
                # Skip header from device; we already wrote our own
                continue

            # Accept rows of two CSV fields, both numeric
            if ',' in line:
                a, b, *rest = [s.strip() for s in line.split(',')]
                if rest:
                    # Ignore lines with more than 2 columns
                    continue
                try:
                    dt = int(float(a))  # allow floats but cast to int ms
                    dp = int(float(b))
                except ValueError:
                    continue
                motion_writer.writerow([dt, dp])
                motion_file.flush()

    except KeyboardInterrupt:
        print("Interrupted by user.")
    finally:
        ser.close()
        motion_file.close()

        # Write resolution file if we captured it
        if res_value is not None:
            with res_path.open('w', newline='') as rf:
                res_writer = csv.writer(rf)
                res_writer.writerow(['key', 'value'])
                res_writer.writerow(['RES_PPMM', f"{res_value:.6f}"])
            print(f"Saved resolution to: {res_path}")

        print(f"Saved motion log to: {motion_path}")


if __name__ == '__main__':
    main()
