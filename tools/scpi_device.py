# SPDX-License-Identifier: MPL-2.0
"""Open a Linux USBTMC device or a raw CDC serial SCPI stream."""

import os
import re
import select
import stat
import termios
import time
import tty
from contextlib import contextmanager
from hashlib import sha256
from pathlib import Path


DEVICE_HELP = "Linux USBTMC or virtual serial device, such as /dev/usbtmc0 or /dev/ttyACM0"
SYSFS_CHAR_DEVICES = Path("/sys/dev/char")


def usb_fingerprint(fd):
    device = os.fstat(fd)
    if not stat.S_ISCHR(device.st_mode):
        return None
    try:
        node = (SYSFS_CHAR_DEVICES / f"{os.major(device.st_rdev)}:{os.minor(device.st_rdev)}").resolve(strict=True)
        for parent in (node, *node.parents):
            vendor = parent / "idVendor"
            if not vendor.is_file():
                continue
            product = (parent / "idProduct").read_text().strip()
            if vendor.read_text().strip() != "0483" or product not in ("572a", "5740"):
                return None
            # Preserve the fingerprint across CDC descriptor changes and USBTMC.
            serial = (parent / "serial").read_text(encoding="ascii").strip().upper()
            prefix = "M45SOFTWARE.COM:CARLOSC-"
            if product == "5740" and serial.startswith(prefix):
                serial = serial[len(prefix):]
            if re.fullmatch(r"[0-9A-F]{24}", serial) and serial not in ("0" * 24, "F" * 24):
                return sha256(bytes.fromhex(serial)).hexdigest()
            return None
    except (OSError, UnicodeError, RuntimeError):
        return None
    return None


def recording_device(device, identity):
    metadata = {"instrument": identity, "transport": getattr(device, "transport", "usbtmc")}
    if fingerprint := getattr(device, "usb_fingerprint", None):
        metadata["usb_fingerprint"] = fingerprint
    return metadata


def verify_same_usb_unit(*recordings):
    known = set()
    complete = True
    for run in recordings:
        fingerprint = run.get("usb_fingerprint")
        if fingerprint is None:
            complete = False
        elif not isinstance(fingerprint, str) or not re.fullmatch(r"[0-9a-f]{64}", fingerprint):
            raise ValueError("recording contains an invalid USB fingerprint")
        else:
            known.add(fingerprint)
    if len(known) > 1:
        raise ValueError("recordings identify different physical USB instruments")
    return complete and bool(known)


class SerialScpi:
    transport = "cdc"

    def __init__(self, fd, timeout):
        self.fd = fd
        self.timeout = timeout
        self.buffer = bytearray()

    def _wait(self, reading, deadline):
        remaining = deadline - time.monotonic()
        if remaining > 0:
            readable, writable, _ = select.select([self.fd] if reading else [], [] if reading else [self.fd], [], remaining)
            if readable or writable:
                return
        operation = "reply" if reading else "write"
        raise TimeoutError(f"SCPI serial {operation} timed out")

    def write(self, data):
        deadline = time.monotonic() + self.timeout
        remaining = memoryview(data)
        while remaining:
            self._wait(False, deadline)
            try:
                sent = os.write(self.fd, remaining)
            except BlockingIOError:
                continue
            if not sent:
                raise OSError("SCPI serial device closed while writing")
            remaining = remaining[sent:]
        return len(data)

    def _fill(self, size, deadline):
        while len(self.buffer) < size:
            self._wait(True, deadline)
            try:
                part = os.read(self.fd, max(4096, min(size - len(self.buffer), 65536)))
            except BlockingIOError:
                continue
            if not part:
                raise OSError("SCPI serial device closed while reading")
            self.buffer.extend(part)

    def read(self, limit):
        if limit <= 0:
            return b""
        deadline = time.monotonic() + self.timeout
        self._fill(1, deadline)
        if self.buffer[0] == ord("#"):
            self._fill(2, deadline)
            digits = self.buffer[1] - ord("0")
            if not 1 <= digits <= 9:
                raise ValueError("invalid SCPI serial block header")
            header = 2 + digits
            self._fill(header, deadline)
            length = self.buffer[2:header]
            if not length.isdigit():
                raise ValueError("invalid SCPI serial block length")
            end = header + int(length) + 1
            if end > limit:
                raise ValueError("SCPI serial block exceeds the reply limit")
            self._fill(end, deadline)
            if self.buffer[end - 1] != ord("\n"):
                raise ValueError("SCPI serial block is missing its LF terminator")
        else:
            while (line := self.buffer.find(b"\n", 0, limit)) < 0:
                if len(self.buffer) >= limit:
                    raise ValueError("SCPI serial text exceeds the reply limit")
                self._fill(len(self.buffer) + 1, deadline)
            end = line + 1
        result = bytes(self.buffer[:end])
        del self.buffer[:end]
        return result


@contextmanager
def open_device(path, *, timeout=205):
    """Choose the transport by device type. The serial deadline covers a slow scope capture."""
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fingerprint = usb_fingerprint(fd)
        if not os.isatty(fd):
            os.set_blocking(fd, True)
            with os.fdopen(fd, "r+b", buffering=0, closefd=False) as device:
                device.usb_fingerprint = fingerprint
                yield device
            return
        saved = termios.tcgetattr(fd)
        try:
            tty.setraw(fd, termios.TCSANOW)
            raw = termios.tcgetattr(fd)
            raw[0] &= ~(termios.IXON | termios.IXOFF | termios.IXANY)
            raw[2] = (raw[2] & ~termios.CRTSCTS) | termios.CLOCAL | termios.CREAD
            raw[4] = raw[5] = termios.B115200
            termios.tcsetattr(fd, termios.TCSANOW, raw)
            termios.tcflush(fd, termios.TCIFLUSH)
            device = SerialScpi(fd, timeout)
            device.usb_fingerprint = fingerprint
            yield device
        finally:
            try:
                termios.tcsetattr(fd, termios.TCSANOW, saved)
            except termios.error:
                # A device unplugged during the run can no longer restore its settings.
                pass
    except termios.error as exc:
        raise OSError(f"{path}: {exc}") from exc
    finally:
        os.close(fd)
