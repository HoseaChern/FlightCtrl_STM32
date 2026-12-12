"""Resolve USART adapter device paths by USB vendor and product ID."""

import argparse
import sys

from serial.tools import list_ports

ROLES = {
    "log": (0x0403, 0x6001),
    "hil": (0x10C4, 0xEA60),
}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=sorted(ROLES))
    args = parser.parse_args()

    vid, pid = ROLES[args.role]
    matches = [
        port.device
        for port in list_ports.comports()
        if port.vid == vid and port.pid == pid
    ]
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
