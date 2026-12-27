"""Tests of the scripts' port handling: python tools/test_fnb58_port.py"""

import importlib.util
import sys
import types
import unittest
from contextlib import redirect_stderr
from io import StringIO
from pathlib import Path
from unittest import mock

TOOLS = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS))
import fnb58_port  # noqa: E402


def script(name):
    spec = importlib.util.spec_from_file_location(name.replace("-", "_"), TOOLS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def connected(*ports):
    found = [types.SimpleNamespace(device=d, vid=v, pid=p) for d, v, p in ports]
    return mock.patch("serial.tools.list_ports.comports", return_value=found)


TESTER = ("COM6", 0x2E3C, 0x5558)
BOOTLOADER = ("COM8", 0x2E3C, 0x5740)
OTHER = ("COM3", 0x1A86, 0x7523)


class FindPort(unittest.TestCase):
    def test_the_only_tester(self):
        with connected(OTHER, TESTER):
            self.assertEqual(fnb58_port.find_port(), "COM6")

    def test_the_tester_as_a_k2(self):
        with connected(OTHER, ("COM9", 0x0716, 0x5060)):
            self.assertEqual(fnb58_port.find_port(), "COM9")

    def test_the_bootloader(self):
        with connected(OTHER, BOOTLOADER):
            self.assertEqual(fnb58_port.find_port(), "COM8")

    def test_none_or_two_is_refused(self):
        for ports, text in (((OTHER,), "no FNB58"), ((TESTER, ("COM9", 0x2E3C, 0x5740)), "COM6, COM9")):
            with connected(*ports), self.assertRaisesRegex(fnb58_port.PortError, text):
                fnb58_port.find_port()


class WaitForBootloader(unittest.TestCase):
    def wait(self, *ports):
        """The port wait_for_port opens after the app on COM6 rebooted."""
        flash = script("fnb58-flash")
        present = [p[0] for p in ports]

        def open_port(port, *_, **__):
            if port not in present:
                raise flash.serial.SerialException(port)
            return port

        with connected(*ports), mock.patch.object(flash.time, "sleep"), \
                mock.patch.object(flash.serial, "Serial", open_port):
            return flash.wait_for_port("COM6", 0.2)

    def test_on_its_own_port(self):
        self.assertEqual(self.wait(OTHER, BOOTLOADER), "COM8")

    def test_on_the_old_firmwares_port(self):
        self.assertEqual(self.wait(OTHER, ("COM6", 0x2E3C, 0x5740)), "COM6")

    def test_missing(self):
        with self.assertRaises(SystemExit):
            self.wait(OTHER)


class Arguments(unittest.TestCase):
    def check(self, name, file, argv, want):
        with connected(TESTER):
            args = script(name).parse_args(argv)
        self.assertEqual((args.port, getattr(args, file)), want, argv)

    def test_port_is_optional(self):
        for name, file, out in (("fnb58-flash", "image", "app.bin"),
                                ("fnb58-rec-export", "csv", "out.csv"),
                                ("fnb58-shot", "out", "out.png")):
            self.check(name, file, [out], ("COM6", out))
            self.check(name, file, ["COM7", out], ("COM7", out))
            self.check(name, file, ["/dev/ttyACM0", out], ("/dev/ttyACM0", out))

    def test_options(self):
        self.check("fnb58-flash", "image", ["--info-only"], ("COM6", None))
        self.check("fnb58-flash", "image", ["com7", "--info-only"], ("com7", None))
        self.check("fnb58-flash", "image", ["--adopt", "app.bin"], ("COM6", "app.bin"))
        self.check("fnb58-flash", "image", ["COM7", "--adopt", "app.bin"], ("COM7", "app.bin"))
        self.check("fnb58-rec-export", "csv", ["--info-only"], ("COM6", None))
        self.check("fnb58-rec-export", "csv", ["o.csv", "--start", "5"], ("COM6", "o.csv"))

    def test_missing_file_is_refused(self):
        for name in ("fnb58-flash", "fnb58-rec-export", "fnb58-shot"):
            for argv in ([], ["COM6"]):
                with connected(TESTER), redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                    script(name).parse_args(argv)


if __name__ == "__main__":
    unittest.main()
