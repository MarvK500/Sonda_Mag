#!/usr/bin/env python3
"""
Capture and analyze TMAG5170 magnetic sensor measurements from STM32 over UART.

Features:
  - Interactive COM port selection and measurement duration prompts.
  - Interactive loop to run multiple consecutive captures.
  - Conversions from raw ADC values to magnetic flux density (mT).
  - Rich CLI statistics report (sampling rate, standard deviation, peak-to-peak noise).
  - Multi-tab Excel export with custom styling, statistics, and metadata.
"""

from __future__ import annotations

import argparse
import math
import statistics
import sys
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Tuple

# Check required third-party packages
IMPORT_ERROR = None
try:
    from openpyxl import Workbook
    from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
    from openpyxl.utils import get_column_letter
except ImportError:
    Workbook = None
    IMPORT_ERROR = "Missing openpyxl. Install via: python -m pip install openpyxl pyserial"

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None
    IMPORT_ERROR = "Missing pyserial. Install via: python -m pip install openpyxl pyserial"

# Sensor full scale settings (TMAG5170 Range Code 2 = +/-100 mT)
MAGNETIC_FULL_SCALE_MT = 100.0
SIGNED_16_BIT_COUNTS = 32768.0


def raw_to_millitesla(raw: int) -> float:
    """Convert raw 16-bit signed integer to milliTesla (mT)."""
    return float(raw) * MAGNETIC_FULL_SCALE_MT / SIGNED_16_BIT_COUNTS


@dataclass(frozen=True)
class Sample:
    sequence: int
    x_raw: int
    y_raw: int
    z_raw: int
    received_s: float

    @property
    def x_mT(self) -> float:
        return raw_to_millitesla(self.x_raw)

    @property
    def y_mT(self) -> float:
        return raw_to_millitesla(self.y_raw)

    @property
    def z_mT(self) -> float:
        return raw_to_millitesla(self.z_raw)

    @property
    def magnitude_mT(self) -> float:
        return math.sqrt(self.x_mT**2 + self.y_mT**2 + self.z_mT**2)


def get_available_ports() -> List[Tuple[str, str]]:
    """Return a list of available (port, description) tuples."""
    if list_ports is None:
        return []
    return [(p.device, p.description) for p in list_ports.comports()]


def select_com_port() -> str:
    """Interactively ask the user to select a COM port."""
    ports = get_available_ports()
    if not ports:
        print("[-] Warning: No active COM ports detected by OS.")
        return input("    Enter COM port manually (e.g., COM3 or /dev/ttyUSB0): ").strip()

    print("\n--- Available Serial Ports ---")
    for idx, (port, desc) in enumerate(ports, start=1):
        print(f"  [{idx}] {port} - ({desc})")

    while True:
        choice = input(f"\nSelect COM port [1-{len(ports)}] (default: 1): ").strip()
        if not choice:
            return ports[0][0]
        if choice.isdigit():
            idx = int(choice)
            if 1 <= idx <= len(ports):
                return ports[idx - 1][0]
        # Allow typing the exact name (e.g. COM6)
        for port, _ in ports:
            if choice.upper() == port.upper():
                return port
        print("Invalid selection. Please enter a valid list index or port name.")


def prompt_duration_seconds() -> float:
    """Prompt the user for measurement duration in seconds."""
    while True:
        value = input("\nEnter measurement duration in seconds (e.g., 5 or 2.5): ").strip()
        try:
            duration_s = float(value)
            if duration_s > 0:
                return duration_s
            print("Error: Duration must be strictly greater than zero.")
        except ValueError:
            print("Error: Please enter a valid numeric value.")


def parse_end_line(line: str) -> Dict[str, int]:
    """Parse firmware END line stats into a key-value dictionary."""
    stats: Dict[str, int] = {}
    for field in line.split(",")[1:]:
        if "=" in field:
            k, v = field.split("=", 1)
            try:
                stats[k.strip()] = int(v.strip())
            except ValueError:
                pass
    return stats


def save_excel(path: Path, samples: List[Sample], firmware_stats: Dict[str, int]) -> Path:
    """Export measurements, descriptive stats, and firmware details to styled Excel file."""
    timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    out_path = path.parent / f"{path.stem}_{timestamp}.xlsx"
    out_path.parent.mkdir(parents=True, exist_ok=True)

    wb = Workbook()

    # Define Shared Styling
    font_header = Font(name="Calibri", size=11, bold=True, color="FFFFFF")
    fill_header = PatternFill(start_color="1F4E79", end_color="1F4E79", fill_type="solid")
    border_thin = Border(
        left=Side(style="thin", color="D9D9D9"),
        right=Side(style="thin", color="D9D9D9"),
        top=Side(style="thin", color="D9D9D9"),
        bottom=Side(style="thin", color="D9D9D9"),
    )

    # Sheet 1: Raw Measurements
    ws_data = wb.active
    ws_data.title = "Measurements"
    headers = [
        "Sequence", "X Raw", "Y Raw", "Z Raw",
        "X (mT)", "Y (mT)", "Z (mT)", "Magnitude (mT)", "Received (s)"
    ]
    ws_data.append(headers)

    for cell in ws_data[1]:
        cell.font = font_header
        cell.fill = fill_header
        cell.alignment = Alignment(horizontal="center", vertical="center")

    for s in samples:
        ws_data.append([
            s.sequence, s.x_raw, s.y_raw, s.z_raw,
            s.x_mT, s.y_mT, s.z_mT, s.magnitude_mT, s.received_s
        ])

    # Format numeric columns
    for row in ws_data.iter_rows(min_row=2, min_col=5, max_col=8):
        for cell in row:
            cell.number_format = "0.000000"
            cell.border = border_thin
    for row in ws_data.iter_rows(min_row=2, min_col=9, max_col=9):
        for cell in row:
            cell.number_format = "0.0000000"
            cell.border = border_thin

    ws_data.freeze_panes = "A2"
    ws_data.auto_filter.ref = ws_data.dimensions

    # Sheet 2: Statistics Summary
    ws_stats = wb.create_sheet(title="Statistics")
    stats_headers = ["Axis", "Min (mT)", "Max (mT)", "Mean (mT)", "Std Dev (mT)", "Pk-to-Pk Noise (mT)"]
    ws_stats.append(stats_headers)
    for cell in ws_stats[1]:
        cell.font = font_header
        cell.fill = fill_header
        cell.alignment = Alignment(horizontal="center")

    if samples:
        series = {
            "X Axis": [s.x_mT for s in samples],
            "Y Axis": [s.y_mT for s in samples],
            "Z Axis": [s.z_mT for s in samples],
            "Vector Magnitude": [s.magnitude_mT for s in samples],
        }

        for label, vals in series.items():
            mn, mx = min(vals), max(vals)
            avg = statistics.fmean(vals)
            stdev = statistics.stdev(vals) if len(vals) > 1 else 0.0
            ptp = mx - mn
            ws_stats.append([label, mn, mx, avg, stdev, ptp])

        for row in ws_stats.iter_rows(min_row=2, min_col=2, max_col=6):
            for cell in row:
                cell.number_format = "0.000000"
                cell.border = border_thin

    # Sheet 3: Firmware Diagnostic Info
    ws_info = wb.create_sheet(title="Firmware & Run Info")
    ws_info.append(["Property", "Value"])
    ws_info[1][0].font = font_header
    ws_info[1][0].fill = fill_header
    ws_info[1][1].font = font_header
    ws_info[1][1].fill = fill_header

    info_data = [
        ("Capture Timestamp", datetime.now().strftime("%Y-%m-%d %H:%M:%S")),
        ("Samples Captured (PC)", len(samples)),
        ("Full Scale Range", f"±{MAGNETIC_FULL_SCALE_MT} mT"),
    ]
    for k, v in firmware_stats.items():
        info_data.append((f"FW Counter: {k}", v))

    for k, v in info_data:
        ws_info.append([k, v])

    for row in ws_info.iter_rows(min_row=2, min_col=1, max_col=2):
        for cell in row:
            cell.border = border_thin

    # Auto-adjust column widths across all worksheets
    for sheet in wb.worksheets:
        for col in sheet.columns:
            max_len = max(len(str(cell.value or "")) for cell in col)
            col_letter = get_column_letter(col[0].column)
            sheet.column_dimensions[col_letter].width = max(max_len + 3, 12)

    wb.save(out_path)
    return out_path


def print_formatted_report(
    samples: List[Sample],
    firmware_stats: Dict[str, int],
    elapsed_s: float,
    excel_path: Path,
) -> None:
    """Print clean formatted CLI metrics report."""
    border_line = "=" * 65
    sub_line = "-" * 65

    print(f"\n{border_line}")
    print(" " * 20 + "MEASUREMENT REPORT SUMMARY")
    print(border_line)

    print(f" Excel Saved To       : {excel_path.resolve()}")
    print(f" Execution Duration   : {elapsed_s:.3f} s")
    print(f" Received Sample Count: {len(samples)}")

    if len(samples) > 1:
        intervals = [
            (samples[i].received_s - samples[i - 1].received_s) * 1000.0
            for i in range(1, len(samples))
        ]
        avg_int = statistics.fmean(intervals)
        rate_hz = (1000.0 / avg_int) if avg_int > 0 else 0.0
        print(f" Mean Rx Interval     : {avg_int:.3f} ms (~{rate_hz:.2f} Hz)")

    # Data integrity & sequence checks
    seqs = [s.sequence for s in samples]
    missing = [n for n in range(min(seqs), max(seqs) + 1) if n not in seqs] if seqs else []
    duplicates = len(seqs) - len(set(seqs))

    print(f"\n{sub_line}")
    print(" DATA INTEGRITY & SEQUENCE CHECKS")
    print(sub_line)
    print(f" First/Last Sequence ID: {min(seqs, default=0)} / {max(seqs, default=0)}")
    print(f" Duplicate Sequence IDs: {duplicates}")
    print(f" Missing Sequence IDs  : {len(missing)}")
    if missing:
        preview = ", ".join(map(str, missing[:15]))
        suffix = "..." if len(missing) > 15 else ""
        print(f" Missing IDs List      : {preview} {suffix}")

    # Magnetic field stats
    if samples:
        print(f"\n{sub_line}")
        print(" MAGNETIC FIELD METRICS (milliTesla - mT)")
        print(sub_line)
        print(f"{'Axis':<12}{'Min':>10}{'Max':>10}{'Mean':>10}{'StdDev':>10}{'Pk-Pk':>10}")
        print(sub_line)

        series = [
            ("X", [s.x_mT for s in samples]),
            ("Y", [s.y_mT for s in samples]),
            ("Z", [s.z_mT for s in samples]),
            ("Magnitude", [s.magnitude_mT for s in samples]),
        ]

        for label, vals in series:
            mn, mx = min(vals), max(vals)
            avg = statistics.fmean(vals)
            std = statistics.stdev(vals) if len(vals) > 1 else 0.0
            ptp = mx - mn
            print(f"{label:<12}{mn:>10.3f}{mx:>10.3f}{avg:>10.3f}{std:>10.3f}{ptp:>10.3f}")

    # Firmware internal counters
    if firmware_stats:
        print(f"\n{sub_line}")
        print(" FIRMWARE INTERNAL DIAGNOSTICS")
        print(sub_line)
        for key in [
            "duration_ms", "elapsed_ms", "alerts", "samples", "transmitted",
            "skipped", "queue_overflows", "spi_errors", "uart_errors", "discarded_pending"
        ]:
            if key in firmware_stats:
                print(f" {key.replace('_', ' ').capitalize():<25}: {firmware_stats[key]}")

    # Health evaluation
    fw_overflows = firmware_stats.get("queue_overflows", 0)
    fw_spi_errs = firmware_stats.get("spi_errors", 0)
    fw_uart_errs = firmware_stats.get("uart_errors", 0)

    is_clean = (
        len(missing) == 0
        and duplicates == 0
        and fw_overflows == 0
        and fw_spi_errs == 0
        and fw_uart_errs == 0
    )

    print(f"\n{border_line}")
    if is_clean:
        print(" STATUS RESULT: PASS (Zero data loss or hardware errors observed)")
    else:
        print(" STATUS RESULT: WARNING (Dropped frames or hardware errors detected)")
    print(f"{border_line}\n")


def capture(port: str, baud: int, duration_s: float, output: Path, timeout_s: float) -> int:
    """Execute serial acquisition loop and log metrics."""
    duration_ms = max(1, round(duration_s * 1000.0))
    samples: List[Sample] = []
    firmware_stats: Dict[str, int] = {}

    print(f"\n[+] Connecting to serial port '{port}' at {baud} baud...")
    try:
        connection = serial.Serial(port=port, baudrate=baud, timeout=0.2)
    except serial.SerialException as exc:
        print(f"[-] Error: Could not open {port}: {exc}", file=sys.stderr)
        return 2

    with connection:
        time.sleep(0.2)
        connection.reset_input_buffer()
        connection.reset_output_buffer()

        # Command start string transmission
        cmd = f"START,{duration_ms}\n".encode("ascii")
        connection.write(cmd)
        connection.flush()
        print(f"[+] Transmitted request: START,{duration_ms} ms")

        start_time = time.monotonic()
        deadline = start_time + duration_s + timeout_s
        started = False

        while time.monotonic() < deadline:
            raw_line = connection.readline()
            if not raw_line:
                continue

            rx_time = time.monotonic() - start_time
            line = raw_line.decode("ascii", errors="replace").strip()
            if not line:
                continue

            if line.startswith("STARTED,"):
                started = True
                print(f"[+] Firmware Ack: {line}")
                continue

            if line.startswith("END,"):
                firmware_stats = parse_end_line(line)
                break

            if line.startswith("ERROR,"):
                print(f"[-] Firmware Error Response: {line}", file=sys.stderr)
                return 3

            fields = line.split(",")
            if len(fields) != 4:
                continue

            try:
                sample = Sample(
                    sequence=int(fields[0]),
                    x_raw=int(fields[1]),
                    y_raw=int(fields[2]),
                    z_raw=int(fields[3]),
                    received_s=rx_time,
                )
                samples.append(sample)
            except ValueError:
                continue

        elapsed_s = time.monotonic() - start_time

        if not started:
            print("[-] Error: MCU did not return 'STARTED' acknowledgment.", file=sys.stderr)
        if not firmware_stats:
            print("[-] Warning: Timed out waiting for 'END' sequence summary from MCU.", file=sys.stderr)
            connection.write(b"STOP\n")
            connection.flush()

    excel_file = save_excel(output, samples, firmware_stats)
    print_formatted_report(samples, firmware_stats, elapsed_s, excel_file)
    return 0 if firmware_stats else 4


def build_parser() -> argparse.ArgumentParser:
    """Build CLI argument structure."""
    parser = argparse.ArgumentParser(
        description="Capture and analyze TMAG5170 magnetic field measurement data."
    )
    parser.add_argument("--port", help="Serial COM port name (e.g. COM3 or /dev/ttyUSB0). Prompted if missing.")
    parser.add_argument("--duration", type=float, help="Measurement duration in seconds. Prompted if missing.")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default: 115200)")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("tmag_samples.xlsx"),
        help="Base path for Excel output (default: tmag_samples.xlsx)",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=10.0,
        help="Queue draining timeout extension (default: 10s)",
    )
    return parser


def main() -> int:
    if IMPORT_ERROR is not None:
        print(f"[-] Startup Error: {IMPORT_ERROR}", file=sys.stderr)
        return 1

    args = build_parser().parse_args()

    current_port = args.port
    current_duration = args.duration

    while True:
        # Ask for parameters if they are not set yet
        if not current_port:
            current_port = select_com_port()
        if current_duration is None:
            current_duration = prompt_duration_seconds()

        exit_code = capture(current_port, args.baud, current_duration, args.output, args.timeout)

        # Ask if the user wants to run another capture
        print("-" * 65)
        repeat = input("Do you want to run another capture? [y/N]: ").strip().lower()
        if repeat not in ("y", "yes"):
            print("\nExiting. Goodbye!")
            return exit_code

        # Option to change settings for the next run
        change_settings = input("Keep same COM port & duration? [Y/n]: ").strip().lower()
        if change_settings in ("n", "no"):
            current_port = None
            current_duration = None


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\n[!] Data capture canceled by user.")
        sys.exit(130)