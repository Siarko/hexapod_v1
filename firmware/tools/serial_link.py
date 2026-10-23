"""The robot's serial link (firmware src/web/serialLink.h): JSON lines both ways, files as base64 lines.

Python standard library only (termios). Port: $HEXAPOD_SERIAL or /dev/ttyUSB0, 921600 Bd. The port is
opened without touching DTR / RTS beyond what Linux does on open.
"""
import base64
import binascii
import json
import os
import select
import termios
import time
import zlib

BAUD = termios.B921600
DEFAULT_PORT = os.environ.get("HEXAPOD_SERIAL", "/dev/ttyUSB0")


class SerialLink:
    def __init__(self, port=DEFAULT_PORT):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0                                   # iflag: raw
        attrs[1] = 0                                   # oflag
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0                                   # lflag: no echo, no canonical mode
        attrs[4] = attrs[5] = BAUD
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        self.buffer = b""

    def close(self):
        os.close(self.fd)

    def send(self, message):
        data = (json.dumps(message, separators=(",", ":")) + "\n").encode()
        while data:
            try:
                data = data[os.write(self.fd, data):]
            except BlockingIOError:
                select.select([], [self.fd], [], 1)

    def lines(self, timeout):
        """Lines as they come until timeout seconds without any"""
        while True:
            while b"\n" in self.buffer:
                line, self.buffer = self.buffer.split(b"\n", 1)
                yield line.rstrip(b"\r").decode(errors="replace")
            ready, _, _ = select.select([self.fd], [], [], timeout)
            if not ready:
                return
            try:
                self.buffer += os.read(self.fd, 65536)
            except BlockingIOError:
                continue                               # ready but nothing to read (another reader of the port took it)

    def request(self, message, answer_type, timeout=5):
        """Send a message, wait for the JSON: line of answer_type -> its data"""
        self.send(message)
        for line in self.lines(timeout):
            if line.startswith("JSON:"):
                try:
                    reply = json.loads(line[5:])
                except ValueError:
                    continue
                if reply.get("type") == answer_type:
                    return reply.get("data")
        raise TimeoutError(f"no {answer_type} from the robot on the serial port")

    def get_file(self, path, progress=None):
        """A file from the robot's SD card -> bytes (checked: size and CRC32). On a failure or Ctrl+C the robot is told
        to stop sending (fileCancel) - it would stream the rest of the file and no robotState meanwhile"""
        self.send({"type": "fileGet", "data": {"path": path}})
        done = False
        try:
            data = self._receive_file(path, progress)
            done = True
            return data
        finally:
            if not done:
                self.send({"type": "fileCancel"})

    def _receive_file(self, path, progress):
        data, size, started = bytearray(), None, time.time()
        for line in self.lines(5):
            if not line.startswith("FILE:"):
                continue                               # the robot's other output (logs, state)
            body = line[5:]
            # control lines by their word + space: a base64 data line can start with "END" too
            try:
                if body.startswith("ERROR "):
                    raise IOError(f"{path}: {body[6:]}")
                if body.startswith("BEGIN "):
                    size = int(body.split()[1])
                    continue
                if body.startswith("END "):
                    _, length, crc = body.split()
                    if int(length) != len(data) or int(crc, 16) != zlib.crc32(data):
                        raise IOError(f"{path}: transfer damaged ({len(data)} of {length} bytes, CRC mismatch)")
                    return bytes(data)
                data += base64.b64decode(body, validate=True)
            except (ValueError, binascii.Error) as e:
                raise IOError(f"{path}: a damaged line ({e})")
            if progress and size:
                progress(len(data), size, time.time() - started)
        raise TimeoutError(f"{path}: the transfer stopped ({len(data)} bytes)")
