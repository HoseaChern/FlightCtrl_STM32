import argparse
import itertools
import statistics
import struct
import time

import serial

FRAME_LEN = 20
HEAD1 = 0xAA
HEAD2 = 0x55
ID_TELEMETRY = 0x02
ID_SETPOINT = 0x03
ID_STATUS = 0x04


def build_frame(msg_id: int, count: int, payload: bytes) -> bytes:
    if len(payload) != 14:
        raise ValueError("payload must be 14 bytes")
    frame = bytearray([HEAD1, HEAD2, FRAME_LEN, msg_id, count & 0xFF])
    frame.extend(payload)
    checksum = 0
    for byte in frame:
        checksum ^= byte
    frame.append(checksum)
    return bytes(frame)


class Parser:
    def __init__(self) -> None:
        self.buffer = bytearray()
        self.checksum_errors = 0
        self.frames = []

    def feed(self, data: bytes) -> None:
        self.buffer.extend(data)
        while True:
            start = self.buffer.find(bytes([HEAD1, HEAD2]))
            if start < 0:
                self.buffer = self.buffer[-1:]
                return
            if start > 0:
                del self.buffer[:start]
            if len(self.buffer) < FRAME_LEN:
                return
            if self.buffer[2] != FRAME_LEN:
                del self.buffer[0]
                continue
            frame = bytes(self.buffer[:FRAME_LEN])
            del self.buffer[:FRAME_LEN]
            checksum = 0
            for byte in frame:
                checksum ^= byte
            if checksum != 0:
                self.checksum_errors += 1
                continue
            self.frames.append((frame[3], frame[4], frame[5:19], time.monotonic()))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--frames", type=int, default=2000)
    args = parser.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0)
    parser = Parser()
    payload = struct.pack("<hhhH6s", 0, 0, 0, 1500, b"\0" * 6)

    next_send = time.monotonic()
    for seq in range(args.frames):
        ser.write(build_frame(ID_SETPOINT, seq, payload))
        if ser.in_waiting:
            parser.feed(ser.read(ser.in_waiting))
        next_send += 0.005
        delay = next_send - time.monotonic()
        if delay > 0:
            time.sleep(delay)

    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        if ser.in_waiting:
            parser.feed(ser.read(ser.in_waiting))
        else:
            time.sleep(0.001)
    ser.close()

    telemetry = [frame for frame in parser.frames if frame[0] == ID_TELEMETRY]
    status = [frame for frame in parser.frames if frame[0] == ID_STATUS]
    times = [frame[3] for frame in telemetry]
    counts = [frame[1] for frame in telemetry]
    lost = 0
    for previous, current in itertools.pairwise(counts):
        gap = (current - previous - 1) & 0xFF
        lost += gap
    received = len(telemetry)
    loss_rate = lost / (received + lost) if received + lost else 1.0
    intervals = [(b - a) * 1000.0 for a, b in itertools.pairwise(times)]

    print(f"sent={args.frames}")
    print(f"received={received}")
    print(f"checksum_errors={parser.checksum_errors}")
    print(f"lost={lost}")
    print(f"loss_rate={loss_rate:.6f}")
    if intervals:
        print(f"interval_ms_mean={statistics.mean(intervals):.3f}")
        print(f"interval_ms_min={min(intervals):.3f}")
        print(f"interval_ms_max={max(intervals):.3f}")
        print(f"interval_ms_stdev={statistics.pstdev(intervals):.3f}")
    else:
        print("interval_ms_mean=nan")
        print("interval_ms_min=nan")
        print("interval_ms_max=nan")
        print("interval_ms_stdev=nan")

    status_times = [frame[3] for frame in status]
    if len(status_times) > 1:
        status_intervals = [
            (b - a) * 1000.0 for a, b in itertools.pairwise(status_times)
        ]
        print(f"status_received={len(status)}")
        print(f"status_interval_ms_mean={statistics.mean(status_intervals):.3f}")
        print(f"status_interval_ms_stdev={statistics.pstdev(status_intervals):.3f}")
    else:
        status_intervals = []
        print(f"status_received={len(status)}")
        print("status_interval_ms_mean=nan")
        print("status_interval_ms_stdev=nan")

    if status:
        payload = status[-1][2]
        print(f"status_state={payload[10]}")
        print(f"status_flags=0x{payload[11]:02x}")
    else:
        print("status_state=nan")
        print("status_flags=nan")

    ok = (
        received > 0
        and parser.checksum_errors == 0
        and loss_rate < 0.001
        and 4.5 <= statistics.mean(intervals) <= 5.5
        and (not status_intervals or 90.0 <= statistics.mean(status_intervals) <= 110.0)
    )
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
