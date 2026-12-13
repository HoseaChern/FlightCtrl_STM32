"""Resolve USART adapter device paths by USB vendor and product ID.

The enumeration order of USB-serial adapters is not stable, so firmware scripts
must not hard-code ttyUSB0/ttyUSB1. This tool maps a logical role to a VID:PID
pair and fails when zero or multiple adapters match.

Roles:
    log  USART1 debug adapter, FTDI 0403:6001
    hil  USART6 simulation adapter, CP210x 10c4:ea60

Usage:
    python3 tools/serial_ports.py hil
    DEV_HIL=$(python3 tools/serial_ports.py hil)

Called by the reproduction commands in docs/reproduction.md and by the HIL
launch recipes in the FlightCtrl_Gazebo repository.
"""

import argparse
import sys

from serial.tools import list_ports

ROLES = {
    "log": (0x0403, 0x6001),
    "hil": (0x10C4, 0xEA60),
}


def main() -> int:
    """Print the unique device path for one role, or return non-zero."""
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
