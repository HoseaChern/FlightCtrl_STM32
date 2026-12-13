"""按 USB VID:PID 解析 USART 适配器设备路径.

USB 串口的枚举顺序不稳定, 固件脚本不能写死 ttyUSB0/ttyUSB1. 本工具把逻辑
角色映射到 VID:PID, 并在匹配数量不是 1 时失败.

角色:
    log  USART1 调试口, FTDI 0403:6001
    hil  USART6 仿真口, CP210x 10c4:ea60

用法:
    python3 tools/serial_ports.py hil
    DEV_HIL=$(python3 tools/serial_ports.py hil)

被 docs/reproduction.md 的复现命令与 FlightCtrl_Gazebo 的 HIL launch 使用.
"""

import argparse
import sys

from serial.tools import list_ports

ROLES = {
    "log": (0x0403, 0x6001),
    "hil": (0x10C4, 0xEA60),
}


def main() -> int:
    """输出指定角色唯一的设备路径; 找不到或多个匹配时返回非零."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=sorted(ROLES))
    args = parser.parse_args()

    vid, pid = ROLES[args.role]
    matches = [port.device for port in list_ports.comports() if port.vid == vid and port.pid == pid]
    if len(matches) != 1:
        print(
            f"expected one adapter with VID:PID {vid:04x}:{pid:04x}, "
            f"found {len(matches)}: {matches}",
            file=sys.stderr,
        )
        return 1

    print(matches[0])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
