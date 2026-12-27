"""The tester's serial port, shared by the fnb58-*.py scripts.

The app (console and PC link in one USB device) and the bootloader have
different USB ids, so Windows gives them different COM ports. The app has the
WITRN K2's id while SETTINGS > PC PROTOCOL is K2 (a real K2 has no COM port).
Firmware up to v0.9.8 has the bootloader's id.
"""

import re

APP_ID = (0x2E3C, 0x5558)
APP_K2_ID = (0x0716, 0x5060)
BOOTLOADER_ID = (0x2E3C, 0x5740)
PORT_NAME = re.compile(r"(\\\\\.\\)?COM\d+|/dev/.+", re.IGNORECASE)


class PortError(Exception):
    pass


def find_port():
    """The port of the only connected tester; PortError if there is not
    exactly one."""
    from serial.tools import list_ports

    ports = [p.device for p in list_ports.comports() if (p.vid, p.pid) in (APP_ID, APP_K2_ID, BOOTLOADER_ID)]
    if not ports:
        raise PortError("no FNB58 found (USB 2E3C:5558, 0716:5060 or 2E3C:5740). Is its PC port connected?")
    if len(ports) > 1:
        raise PortError(f"more than one FNB58 found: {', '.join(ports)}. "
                        f"Give the port first, e.g. {ports[0]}")
    return ports[0]


def split_port(port, file):
    """`[port] [file]` as argparse filled them: a lone argument that is not a
    port name is the file."""
    if port is not None and file is None and not PORT_NAME.fullmatch(port):
        return None, port
    return port, file
