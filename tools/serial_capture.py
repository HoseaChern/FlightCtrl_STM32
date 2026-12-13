"""Capture complete ASCII log lines from USART1 for a fixed duration.

USART1 carries timestamped firmware logs rather than binary frames. This tool
reassembles lines split across reads, optionally keeps only selected prefixes
([BOOT], [KEY], [FSM], [STAT]) and can drop consecutive duplicates caused by
periodic summaries.

Usage:
    python3 tools/serial_capture.py --port /dev/ttyUSB0 --baud 115200 \
        --seconds 600 --out experiments/run/m7.log --prefix '[BOOT],[KEY],[FSM],[STAT]'

Used by the M2/M3/M7 reproduction steps in docs/reproduction.md.
"""

import argparse
import time

import serial


def main() -> int:
    """Read until the deadline and write filtered ASCII lines to --out."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--baud", type=int, required=True)
    parser.add_argument("--seconds", type=float, required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument(
        "--prefix",
        default="",
        help="comma-separated line prefixes to keep, e.g. [BOOT],[STAT],[KEY]",
    )
    parser.add_argument("--dedup", action="store_true", help="drop consecutive duplicate lines")
    args = parser.parse_args()

    prefixes = tuple(part for part in args.prefix.split(",") if part)
    ser = serial.Serial(args.port, args.baud, timeout=0.2)
    deadline = time.monotonic() + args.seconds
    buffer = b""
    last_line = None
    try:
        with open(args.out, "w", encoding="ascii", newline="") as f:
            while time.monotonic() < deadline:
                # Read whatever is available; a 0-byte read still respects timeout.
                data = ser.read(ser.in_waiting or 1)
                if not data:
                    continue
                buffer += data.replace(b"\x00", b"")
                while b"\n" in buffer:
                    raw, buffer = buffer.split(b"\n", 1)
                    text = raw.decode("ascii", errors="ignore").strip("\r")
                    if not text:
                        continue
                    if prefixes and not text.startswith(prefixes):
                        continue
                    if args.dedup and text == last_line:
                        continue
                    f.write(text + "\r\n")
                    f.flush()
                    last_line = text
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
