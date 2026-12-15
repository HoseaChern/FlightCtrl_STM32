"""在指定时长内采集 USART1 的完整 ASCII 日志行.

USART1 输出带时间戳的固件日志而非二进制帧. 本工具把跨多次读取拆开的行重新
拼接, 可选只保留指定前缀 ([BOOT]/[KEY]/[FSM]/[STAT]), 并可丢弃周期汇总
造成的连续重复行.

用法:
    python3 tools/serial_capture.py --port /dev/ttyUSB0 --baud 115200 \
        --seconds 600 --out experiments/run/m7.log --prefix '[BOOT],[KEY],[FSM],[STAT]'

被 docs/reproduction.md 的 M2/M3/M7 复现步骤使用.
"""

import argparse
import time

import serial


def main() -> int:
    """持续读取到截止时间, 把过滤后的 ASCII 行写入 --out."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--baud", type=int, required=True)
    parser.add_argument("--seconds", type=float, required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument(
        "--prefix",
        default="",
        help="保留的行前缀, 逗号分隔, 例如 [BOOT],[STAT],[KEY]",
    )
    parser.add_argument("--dedup", action="store_true", help="丢弃连续重复行")
    parser.add_argument("--echo", action="store_true", help="同时把过滤后的行实时打印到终端")
    args = parser.parse_args()

    prefixes = tuple(part for part in args.prefix.split(",") if part)
    ser = serial.Serial(args.port, args.baud, timeout=0.2)
    deadline = time.monotonic() + args.seconds
    buffer = b""
    last_line = None
    try:
        with open(args.out, "w", encoding="ascii", newline="") as f:
            while time.monotonic() < deadline:
                # 读取当前可用的全部数据; 无数据时由串口超时控制节奏.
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
                    if args.echo:
                        print(text, flush=True)
                    last_line = text
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
