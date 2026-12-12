"""Capture line-oriented ASCII output from a serial port for a fixed duration."""

import argparse
import time

import serial


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--baud", type=int, required=True)
    parser.add_argument("--seconds", type=float, required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.2)
    ser.reset_input_buffer()
    deadline = time.monotonic() + args.seconds
    try:
        with open(args.out, "wb") as f:
            while time.monotonic() < deadline:
                data = ser.readline()
                if data:
                    f.write(data)
                    f.flush()
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
