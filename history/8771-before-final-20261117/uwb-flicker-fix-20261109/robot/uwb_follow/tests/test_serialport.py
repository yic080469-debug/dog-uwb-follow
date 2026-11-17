from __future__ import annotations

import os
import sys
import time
import unittest
from types import SimpleNamespace
from unittest import mock

from uwb_follow.serialport import PosixSerialSource, SerialAccessError, validate_attributes

try:  # Pseudo-terminal regression only runs where POSIX termios exists.
    import pty
    import termios
    import tty
except ImportError:  # pragma: no cover - Windows test host
    pty = termios = tty = None

CONSTS = SimpleNamespace(
    B115200=4098,
    CSIZE=0o60,
    CS8=0o60,
    PARENB=0o400,
    CSTOPB=0o100,
    CRTSCTS=0o20000000000,
    CREAD=0o200,
    IXON=0o2000,
    IXOFF=0o1000,
    IXANY=0o4000,
    ISTRIP=0o40,
    INLCR=0o100,
    IGNCR=0o200,
    ICRNL=0o400,
    PARMRK=0o10,
    IGNBRK=0o1,
    BRKINT=0o2,
    ICANON=0o2,
    ECHO=0o10,
    ECHOE=0o20,
    ECHOK=0o40,
    ECHONL=0o100,
    ISIG=0o1,
    IEXTEN=0o100000,
)


def attributes(iflag: int = 0, cflag: int = 0, lflag: int = 0) -> list:
    return [iflag, 0, cflag | CONSTS.CREAD | CONSTS.CS8, lflag, CONSTS.B115200, CONSTS.B115200, []]


class TermiosValidationTest(unittest.TestCase):
    def test_raw_binary_port_passes(self) -> None:
        self.assertEqual(validate_attributes(attributes(), CONSTS), [])

    def test_input_conversion_flags_are_reported(self) -> None:
        for name in (
            "ISTRIP",
            "INLCR",
            "IGNCR",
            "ICRNL",
            "PARMRK",
            "IGNBRK",
            "BRKINT",
            "IXON",
            "IXOFF",
            "IXANY",
        ):
            with self.subTest(flag=name):
                problems = validate_attributes(attributes(iflag=getattr(CONSTS, name)), CONSTS)
                self.assertTrue(any(name in problem for problem in problems), problems)

    def test_line_discipline_flags_are_reported(self) -> None:
        for name in ("ICANON", "ECHO", "ECHOE", "ECHOK", "ECHONL", "ISIG", "IEXTEN"):
            with self.subTest(flag=name):
                problems = validate_attributes(attributes(lflag=getattr(CONSTS, name)), CONSTS)
                self.assertTrue(any(name in problem for problem in problems), problems)

    def test_receiver_disabled_and_flow_control_are_reported(self) -> None:
        disabled = [0, 0, CONSTS.CS8, 0, CONSTS.B115200, CONSTS.B115200, []]
        self.assertTrue(any("CREAD" in problem for problem in validate_attributes(disabled, CONSTS)))

        flow = attributes(cflag=CONSTS.CRTSCTS)
        self.assertTrue(any("CRTSCTS" in problem for problem in validate_attributes(flow, CONSTS)))

    def test_wrong_baud_is_reported(self) -> None:
        attrs = attributes()
        attrs[4] = 9600
        self.assertTrue(any("B115200" in problem for problem in validate_attributes(attrs, CONSTS)))


class EofHandlingTest(unittest.TestCase):
    def test_ready_but_empty_read_is_a_disconnect(self) -> None:
        source = PosixSerialSource("/dev/ttyS1")
        source._fd = 0
        with mock.patch("uwb_follow.serialport.select.select", return_value=([0], [], [])):
            with mock.patch("uwb_follow.serialport.os.read", return_value=b""):
                with self.assertRaises(SerialAccessError) as caught:
                    source.read(0.1)
        self.assertIn("EOF", str(caught.exception))

    def test_timeout_without_data_is_not_a_disconnect(self) -> None:
        source = PosixSerialSource("/dev/ttyS1")
        source._fd = 0
        with mock.patch("uwb_follow.serialport.select.select", return_value=([], [], [])):
            self.assertEqual(source.read(0.1), b"")


@unittest.skipUnless(sys.platform.startswith("linux") and pty is not None, "Linux pty only")
class PseudoTerminalTest(unittest.TestCase):
    def _pair(self):
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        return master, slave

    def test_canonical_terminal_is_refused_without_modification(self) -> None:
        _master, slave = self._pair()
        before = termios.tcgetattr(slave)
        source = PosixSerialSource(os.ttyname(slave))
        with self.assertRaises(SerialAccessError) as caught:
            source.open()
        self.assertIn("line discipline", str(caught.exception))
        self.assertEqual(termios.tcgetattr(slave), before)

    def test_binary_bytes_are_not_converted(self) -> None:
        master, slave = self._pair()
        tty.setraw(slave, termios.TCSANOW)
        attrs = termios.tcgetattr(slave)
        # tty.setraw clears ECHO but leaves the ECHOE/ECHOK family set; a real
        # `stty raw` port clears them, so do the same before opening.
        attrs[3] &= ~(
            termios.ECHOE
            | termios.ECHOK
            | termios.ECHONL
            | getattr(termios, "ECHOCTL", 0)
            | getattr(termios, "ECHOKE", 0)
        )
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(slave, termios.TCSANOW, attrs)

        source = PosixSerialSource(os.ttyname(slave))
        source.open()
        self.addCleanup(source.close)

        payload = bytes([0xFF, 0x00, 0x0D, 0x0A, 0x11, 0x13, 0x03, 0x1A, 0x7F, 0x80])
        os.write(master, payload)
        received = b""
        deadline = time.monotonic() + 1.0
        while len(received) < len(payload) and time.monotonic() < deadline:
            received += source.read(0.1)
        self.assertEqual(received, payload)


if __name__ == "__main__":
    unittest.main()
