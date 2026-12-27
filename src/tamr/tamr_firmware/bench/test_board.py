"""Gerçek ESP32-S3'te çalışan kart kodunu, `bench` programındaki sanal tekerleklerle dener.

    pio run -e bench -t upload
    python3 -m pytest bench/test_board.py      # port başkaysa: PORT=/dev/ttyACM1

Kart USB'den başka bir yere bağlı olmamalıdır. colcon test bunu çalıştırmaz: donanım ister.
"""

from binascii import crc_hqx
from itertools import pairwise
import math
import os
import struct
import termios
import time
import tty

import pytest

WHEEL_RADIUS, WHEEL_SEPARATION, TICKS_PER_REV = 0.07, 0.32, 40000
ESTOP, COMMAND_TIMEOUT = 1, 2
STATE = struct.Struct("<I2i2f3f3f")


def velocity_frame(linear, angular):
    body = struct.pack("<BBff", 0x01, 8, linear, angular)
    return b"\xa5" + body + struct.pack("<H", crc_hqx(body, 0xFFFF))


class Board:
    def __init__(self, path):
        # base_driver'ın serial_port.cpp'deki açış biçimi
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.buffer = b""
        self.bad = 0

    def run(self, seconds, linear=None, angular=0.0):
        """Komutu 10 Hz'de yineler; bu sürede gelen (ölçümler, durumlar) listelerini döndürür."""
        states, statuses = [], []
        end = time.monotonic() + seconds
        next_command = time.monotonic()
        while (now := time.monotonic()) < end:
            if linear is not None and now >= next_command:
                os.write(self.fd, velocity_frame(linear, angular))
                next_command += 0.1
            try:
                self.buffer += os.read(self.fd, 4096)
            except BlockingIOError:
                time.sleep(0.001)
            self._parse(states, statuses)
        return states, statuses

    def _parse(self, states, statuses):
        while (start := self.buffer.find(b"\xa5")) >= 0:
            self.buffer = self.buffer[start:]
            if len(self.buffer) < 3 or len(self.buffer) < self.buffer[2] + 5:
                return
            size = self.buffer[2]
            body = self.buffer[1:size + 3]
            if struct.unpack_from("<H", self.buffer, size + 3)[0] != crc_hqx(body, 0xFFFF):
                self.bad += 1
                self.buffer = self.buffer[1:]
                continue
            self.buffer = self.buffer[size + 5:]
            if body[0] == 0x10:
                states.append(STATE.unpack(body[2:]))
            elif body[0] == 0x11:
                statuses.append(struct.unpack("<BBH", body[2:]))


@pytest.fixture(scope="module")
def connection():
    board = Board(os.environ.get("PORT", "/dev/ttyACM0"))
    board.run(1.5)  # açılış iletileri ve birikmiş eski ölçümler geçsin
    board.bad = 0
    yield board
    os.close(board.fd)


@pytest.fixture
def board(connection):
    connection.run(1.0, 0.0)
    yield connection
    connection.run(0.3, 0.0)


def velocity(states):
    """Tiklerin farkından (ileri hız, dönüş hızı)."""
    first, last = states[0], states[-1]
    seconds = ((last[0] - first[0]) % 2**32) * 1e-6
    left, right = ((last[i] - first[i]) / TICKS_PER_REV * math.tau * WHEEL_RADIUS / seconds
                   for i in (1, 2))
    return (left + right) / 2.0, (right - left) / WHEEL_SEPARATION


def test_reports_at_a_steady_50_hz(board):
    states, statuses = board.run(5.0, 0.0)
    gaps = [((b[0] - a[0]) % 2**32) / 1000.0 for a, b in pairwise(states)]
    print(f"{len(states)} ölçüm, aralık {min(gaps):.3f}..{max(gaps):.3f} ms")
    assert len(states) == pytest.approx(250, abs=5)
    assert min(gaps) > 19.0 and max(gaps) < 21.0
    assert len(statuses) == pytest.approx(25, abs=2)
    assert {status[0] for status in statuses} == {2}  # PROTOCOL_VERSION
    assert statuses[-1][1] == 0
    assert board.bad == 0


@pytest.mark.parametrize("linear, angular", [
    (0.1, 0.0), (0.5, 0.0), (1.0, 0.0), (-0.5, 0.0), (0.0, 1.0), (0.4, -0.8)])
def test_reaches_the_commanded_speed(board, linear, angular):
    board.run(2.0, linear, angular)
    states, _ = board.run(2.0, linear, angular)
    measured = velocity(states)
    print(f"istenen {linear:+.3f} {angular:+.3f}, ölçülen {measured[0]:+.4f} {measured[1]:+.4f}")
    assert measured == pytest.approx((linear, angular), abs=0.01)
    # Sanal jiroskop tekerleklerin gerçek hızını bildirir: enkoder kaçırsa ikisi ayrışırdı
    gyro = sum(state[7] for state in states) / len(states)
    assert gyro == pytest.approx(measured[1], abs=0.01)


def test_counts_without_jumps_when_the_16_bit_counter_wraps(board):
    states, _ = board.run(4.0, 0.8)
    states += board.run(4.0, -0.8)[0]
    steps = [abs(b[i] - a[i]) for a, b in pairwise(states) for i in (1, 2)]
    assert max(state[1] for state in states) - states[0][1] > 100_000
    assert max(steps) < 1.0 / WHEEL_RADIUS / math.tau * TICKS_PER_REV * 0.021


def test_stops_when_commands_stop(board):
    board.run(2.0, 0.5)
    states, _ = board.run(0.35)  # son komuttan en çok 0.45 s sonra: hâlâ sürüyor
    assert states[-1][3] == pytest.approx(0.5 / WHEEL_RADIUS, rel=0.05)
    states, statuses = board.run(1.0)
    assert states[-1][3:5] == pytest.approx((0.0, 0.0), abs=0.1)
    assert statuses[-1][1] & COMMAND_TIMEOUT


def test_ignores_corrupt_commands(board):
    before = board.run(0.5, 0.0)[1][-1][2]
    frame = bytearray(velocity_frame(0.5, 0.0))
    frame[4] ^= 1
    os.write(board.fd, frame)
    states, statuses = board.run(0.5, 0.0)
    assert statuses[-1][2] == before + 1
    assert states[-1][3:5] == pytest.approx((0.0, 0.0), abs=0.1)
