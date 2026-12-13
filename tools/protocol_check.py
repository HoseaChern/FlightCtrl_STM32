"""Inject 0x03 setpoints over USART6 and measure the 0x02/0x04 response stream.

The tool is a host-side protocol exerciser, not part of the flight control
path. It builds 20-byte frames, sends a mode sequence at 200 Hz, parses the
telemetry and status frames returned by the firmware, and reports checksum
errors, counter loss, frame intervals, PWM output, flags and state transitions.

Usage:
    python3 tools/protocol_check.py --port /dev/ttyUSB0 --frames 2000
    python3 tools/protocol_check.py --port /dev/ttyUSB0 \
        --sequence 1:400,2:100,3:400 --bad-checksum

Used by the M1/M3/M5 protocol acceptance in docs/reproduction.md.
"""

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
    """Wrap a 14-byte payload into the common 20-byte frame with XOR checksum."""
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
    """Incremental frame parser with resynchronisation and checksum accounting."""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.checksum_errors = 0
        self.frames = []

    def feed(self, data: bytes) -> None:
        """Consume arbitrary chunks and append valid (id, count, payload, time) tuples."""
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
    """Run the requested mode sequence and print acceptance metrics."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--frames", type=int, default=2000)
    parser.add_argument("--mode", type=int, default=4)
    parser.add_argument(
        "--sequence",
        default="",
        help="mode sequence, e.g. 1:400,2:100,3:400 (mode:frames)",
    )
    parser.add_argument("--dir-north", type=int, default=0)
    parser.add_argument("--dir-east", type=int, default=0)
    parser.add_argument("--speed", type=int, default=0, help="horizontal speed, cm/s")
    parser.add_argument("--dir-up", type=int, default=0)
    parser.add_argument("--speed-v", type=int, default=0, help="vertical speed, cm/s")
    parser.add_argument(
        "--bad-checksum",
        action="store_true",
        help="corrupt the checksum of every sent frame",
    )
    args = parser.parse_args()

    if args.sequence:
        steps = []
        for token in args.sequence.split(","):
            fields = token.split(":")
            if len(fields) != 2:
                parser.error(f"invalid sequence step: {token}")
            steps.append((int(fields[0]), int(fields[1])))
    else:
        steps = [(args.mode, args.frames)]

    ser = serial.Serial(args.port, args.baud, timeout=0)
    frame_parser = Parser()

    next_send = time.monotonic()
    sent = 0
    for mode, count in steps:
        payload = struct.pack(
            "<bbHbHB6s",
            max(-1, min(1, args.dir_north)),
            max(-1, min(1, args.dir_east)),
            max(0, min(65535, args.speed)),
            max(-1, min(1, args.dir_up)),
            max(0, min(65535, args.speed_v)),
            mode & 0xFF,
            b"\0" * 6,
        )
        for _ in range(count):
            frame = build_frame(ID_SETPOINT, sent, payload)
            if args.bad_checksum:
                frame = frame[:-1] + bytes([frame[-1] ^ 0xFF])
            ser.write(frame)
            sent += 1
            if ser.in_waiting:
                frame_parser.feed(ser.read(ser.in_waiting))
            # Pace at the 200 Hz control period, compensating for loop time.
            next_send += 0.005
            delay = next_send - time.monotonic()
            if delay > 0:
                time.sleep(delay)

    # Drain responses for one second after the last command.
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        if ser.in_waiting:
            frame_parser.feed(ser.read(ser.in_waiting))
        else:
            time.sleep(0.001)
    ser.close()

    telemetry = [frame for frame in frame_parser.frames if frame[0] == ID_TELEMETRY]
    status = [frame for frame in frame_parser.frames if frame[0] == ID_STATUS]
    times = [frame[3] for frame in telemetry]
    counts = [frame[1] for frame in telemetry]
    lost = 0
    for previous, current in itertools.pairwise(counts):
        gap = (current - previous - 1) & 0xFF
        lost += gap
    received = len(telemetry)
    loss_rate = lost / (received + lost) if received + lost else 1.0
    intervals = [(b - a) * 1000.0 for a, b in itertools.pairwise(times)]

    print(f"sent={sent}")
    print(f"received={received}")
    print(f"checksum_errors={frame_parser.checksum_errors}")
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

    if telemetry:
        last = telemetry[-1][2]
        pwm = struct.unpack_from("<HHHH", last, 0)
        ctrl_time = struct.unpack_from("<H", last, 12)[0]
        pwm_max = [
            max(struct.unpack_from("<H", frame[2], 2 * i)[0] for frame in telemetry)
            for i in range(4)
        ]
        print(f"telemetry_pwm={pwm[0]},{pwm[1]},{pwm[2]},{pwm[3]}")
        print(f"telemetry_pwm_max={pwm_max[0]},{pwm_max[1]},{pwm_max[2]},{pwm_max[3]}")
        print(f"telemetry_mode={last[8]}")
        print(f"telemetry_flags=0x{last[9]:02x}")
        flags_or = 0
        for frame in telemetry:
            flags_or |= frame[2][9]
        print(f"telemetry_flags_or=0x{flags_or:02x}")
        print(f"telemetry_ctrl_time_100us={ctrl_time}")

    status_times = [frame[3] for frame in status]
    if len(status_times) > 1:
        status_intervals = [(b - a) * 1000.0 for a, b in itertools.pairwise(status_times)]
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
        status_flags_or = 0
        for frame in status:
            status_flags_or |= frame[2][11]
        print(f"status_flags_or=0x{status_flags_or:02x}")
        states = []
        for frame in status:
            state = frame[2][10]
            if not states or states[-1] != state:
                states.append(state)
        print(f"status_states={states}")
    else:
        print("status_state=nan")
        print("status_flags=nan")
        print("status_states=[]")

    # Acceptance: at least one telemetry frame, no checksum errors, <0.1% loss,
    # 5 ms telemetry interval and 100 ms status interval when present.
    ok = (
        received > 0
        and frame_parser.checksum_errors == 0
        and loss_rate < 0.001
        and 4.5 <= statistics.mean(intervals) <= 5.5
        and (not status_intervals or 90.0 <= statistics.mean(status_intervals) <= 110.0)
    )
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
