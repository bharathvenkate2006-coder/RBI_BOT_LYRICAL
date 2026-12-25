"""Serial lines between the Raspberry Pi and the ESP32 boards, see firmware/*/link.h. Needs only Python itself."""
import os
import termios
import tty


def pack(kind, values):
    text = ' '.join([kind, *(f'{v:.5f}' for v in values)])
    x = 0
    for c in text.encode():
        x ^= c
    return f'{text}*{x:02X}\n'.encode()


def unpack(line):
    """(kind, numbers) or None if the line is damaged."""
    body, star, check = line.strip().rpartition(b'*')
    x = 0
    for c in body:
        x ^= c
    try:
        if not star or int(check, 16) != x:
            return None
        kind, *values = body.decode().split()
        return kind, [float(v) for v in values]
    except ValueError:
        return None


class Port:
    """A serial port that is opened again by itself after the cable was out."""

    def __init__(self, path):
        self.path, self.fd, self.rest = path, None, b''

    def open(self):
        if self.fd is None:
            try:
                fd = os.open(self.path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                tty.setraw(fd)
                a = termios.tcgetattr(fd)
                a[4] = a[5] = termios.B460800
                termios.tcsetattr(fd, termios.TCSANOW, a)
                self.fd, self.rest = fd, b''
            except (OSError, termios.error):
                return False
        return True

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def read(self):
        """All complete good lines since the last call."""
        if not self.open():
            return []
        try:
            new = os.read(self.fd, 4096)
        except BlockingIOError:
            return []
        except OSError:
            self.close()
            return []
        *lines, self.rest = (self.rest + new).split(b'\n')
        self.rest = self.rest[-512:]
        return [m for m in map(unpack, lines) if m]

    def write(self, kind, values):
        if self.open():
            try:
                os.write(self.fd, pack(kind, values))
            except BlockingIOError:
                pass
            except OSError:
                self.close()
