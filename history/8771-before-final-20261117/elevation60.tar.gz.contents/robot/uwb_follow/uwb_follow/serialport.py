"""Read-only, exclusive POSIX serial access.

The UART parameters are validated, never changed.  If the host UART is not
already 115200 8N1 raw, startup fails with an explicit message; the program
does not reconfigure the device or touch the device tree.
"""

from __future__ import annotations

import os
import select
from dataclasses import dataclass
from typing import Callable, Protocol

try:  # POSIX only; tests on other platforms never open a real port.
    import fcntl
    import termios
except ImportError:  # pragma: no cover - exercised on Windows
    fcntl = None  # type: ignore[assignment]
    termios = None  # type: ignore[assignment]

EXPECTED_BAUD = "115200"
READ_CHUNK = 4096


def validate_attributes(attributes: list, consts: object | None = None) -> list[str]:
    """Return every termios setting that would corrupt binary input.

    ``consts`` exists so the checks can be exercised with the Linux flag
    values on a non-Linux test host.  The function never changes the device.
    """
    consts = termios if consts is None else consts
    assert consts is not None
    iflag, _oflag, cflag, lflag, ispeed, ospeed, _cc = attributes
    problems: list[str] = []
    if ispeed != consts.B115200 or ospeed != consts.B115200:
        problems.append(f"speed in/out={ispeed}/{ospeed}, expected B115200")
    if cflag & consts.CSIZE != consts.CS8:
        problems.append("character size is not 8")
    if cflag & consts.PARENB:
        problems.append("parity is enabled")
    if cflag & consts.CSTOPB:
        problems.append("two stop bits are configured")
    crtscts = getattr(consts, "CRTSCTS", 0)
    if crtscts and cflag & crtscts:
        problems.append("hardware flow control (CRTSCTS) is enabled")
    cread = getattr(consts, "CREAD", 0)
    if cread and not cflag & cread:
        problems.append("receiver is disabled (CREAD is clear)")

    flag_names = (
        "IXON",
        "IXOFF",
        "IXANY",
        "ISTRIP",
        "INLCR",
        "IGNCR",
        "ICRNL",
        "PARMRK",
        "IGNBRK",
        "BRKINT",
    )
    enabled = [name for name in flag_names if getattr(consts, name, 0) and iflag & getattr(consts, name, 0)]
    if enabled:
        problems.append("input conversion is enabled: " + ", ".join(enabled))

    local_names = ("ICANON", "ECHO", "ECHOE", "ECHOK", "ECHONL", "ISIG", "IEXTEN")
    enabled_local = [name for name in local_names if getattr(consts, name, 0) and lflag & getattr(consts, name, 0)]
    if enabled_local:
        problems.append("line discipline is not raw: " + ", ".join(enabled_local))
    return problems


class SerialAccessError(RuntimeError):
    """Raised when a serial port cannot be opened or is not configured as expected."""


class ByteSource(Protocol):
    def open(self) -> None: ...
    def read(self, timeout: float) -> bytes: ...
    def close(self) -> None: ...


@dataclass(frozen=True)
class ProcessRef:
    pid: int
    comm: str


def find_processes_using_device(
    device: str,
    proc_root: str = "/proc",
    readlink: Callable[[str], str] | None = None,
) -> list[ProcessRef]:
    """Return other processes that already hold ``device`` open.

    Docker mounts /proc even with ``network_mode: none``.  This sees the
    current PID namespace only, so a host-side debug script must be checked
    with ``fuser``/``lsof`` before the container is started.  When /proc is
    not available the check returns an empty list and startup logs a warning
    instead of pretending the port is free.
    """
    readlink = readlink or os.readlink
    target = os.path.realpath(device)
    refs: dict[int, str] = {}
    try:
        entries = os.listdir(proc_root)
    except OSError:
        return []
    for entry in entries:
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid == os.getpid():
            continue
        fd_dir = os.path.join(proc_root, entry, "fd")
        try:
            fds = os.listdir(fd_dir)
        except OSError:
            continue
        for fd in fds:
            link_path = os.path.join(fd_dir, fd)
            try:
                link = readlink(link_path)
            except OSError:
                continue
            try:
                resolved = os.path.realpath(link if os.path.isabs(link) else os.path.join(fd_dir, link))
            except OSError:
                continue
            if resolved != target:
                continue
            comm = ""
            try:
                with open(os.path.join(proc_root, entry, "comm"), "r", encoding="utf-8") as handle:
                    comm = handle.read().strip()
            except OSError:
                comm = "unknown"
            refs[pid] = comm
            break
    return [ProcessRef(pid=pid, comm=comm) for pid, comm in sorted(refs.items())]


class PosixSerialSource:
    def __init__(self, port: str, baud_label: str = EXPECTED_BAUD):
        self.port_path = port
        self.baud_label = baud_label
        self._fd: int | None = None

    def open(self) -> None:
        if termios is None or fcntl is None:
            raise SerialAccessError("termios/fcntl are unavailable; real serial access requires POSIX")
        flags = os.O_RDONLY | getattr(os, "O_NOCTTY", 0) | getattr(os, "O_NONBLOCK", 0)
        try:
            fd = os.open(self.port_path, flags)
        except OSError as exc:
            raise SerialAccessError(f"cannot open {self.port_path}: {exc}") from exc
        try:
            attributes = termios.tcgetattr(fd)
            problems = self._validate(attributes)
            if problems:
                raise SerialAccessError(
                    f"{self.port_path} termios differs from the required 115200 8N1 raw: "
                    + "; ".join(problems)
                    + " (parameters were not modified)"
                )
            fcntl.ioctl(fd, termios.TIOCEXCL)
        except Exception:
            os.close(fd)
            raise
        self._fd = fd

    def _validate(self, attributes: list) -> list[str]:
        return validate_attributes(attributes)

    def read(self, timeout: float) -> bytes:
        if self._fd is None:
            raise SerialAccessError("serial port is not open")
        try:
            ready, _, _ = select.select([self._fd], [], [], timeout)
        except OSError:
            if self._fd is None:
                return b""
            raise
        if not ready:
            return b""
        try:
            data = os.read(self._fd, READ_CHUNK)
        except BlockingIOError:
            return b""
        except OSError:
            if self._fd is None:
                return b""
            raise
        if not data:
            # select said readable but the read returned nothing: the line
            # hung up.  Do not spin forever pretending the port is healthy.
            raise SerialAccessError(f"{self.port_path} reached EOF (device disconnected)")
        return data

    def close(self) -> None:
        fd, self._fd = self._fd, None
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass
