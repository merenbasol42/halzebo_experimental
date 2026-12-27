"""tamr'ın kart kodu Gazebo'da: seri porttan komut verilir, kartın yolladığı ölçümlerden
hesaplanan yol, robotun Gazebo'daki gerçek konumuyla karşılaştırılır.

ROS düğümü ve pencere yoktur. Gazebo testin içinde adım adım ilerletildiği için komutlar hep
aynı simülasyon anında ulaşır; sonuç bilgisayarın hızına bağlı değildir.
"""

from binascii import crc_hqx
from itertools import pairwise
import math
import os
from pathlib import Path
import struct
import time

from ament_index_python.packages import get_package_share_directory
import gz.math7  # noqa: F401  world_pose'un döndürdüğü tip burada tanımlı
from gz.msgs10.boolean_pb2 import Boolean
from gz.sim8 import Link, Model, TestFixture, World, world_entity
from gz.transport13 import Node
import pytest
import xacro
import yaml


def share(package):
    return Path(get_package_share_directory(package))


MODEL = share("tamr_description") / "urdf" / "tamr.urdf.xacro"
BASE = yaml.safe_load((share("tamr_base") / "config" / "base.yaml").read_text())
WHEEL_RADIUS = BASE["odometry"]["ros__parameters"]["wheel_radius"]
WHEEL_SEPARATION = BASE["odometry"]["ros__parameters"]["wheel_separation"]
TICKS_PER_REV = BASE["base_driver"]["ros__parameters"]["ticks_per_rev"]

WORLD = """<?xml version="1.0"?>
<sdf version="1.10"><world name="test">
  <physics name="1ms" type="ode">
    <max_step_size>0.001</max_step_size><real_time_factor>0</real_time_factor>
  </physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <model name="ground"><static>true</static><link name="link"><collision name="collision">
    <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
  </collision></link></model>
  <include><uri>file://{urdf}</uri><name>tamr</name><pose>0 0 0.01 0 0 0</pose></include>
</world></sdf>"""

COMMAND_PERIOD = 0.05
# protocol.h'deki state_message_t: saat, 2 tik, 2 tekerlek hızı, jiroskop, ivmeölçer
STATE = struct.Struct("<I2i2f3f3f")
STATUS = struct.Struct("<BBH")  # status_message_t: sürüm, bayraklar, bozuk çerçeve
ESTOP, COMMAND_TIMEOUT = 1, 2


def velocity_frame(linear, angular):
    body = struct.pack("<BBff", 0x01, 8, linear, angular)
    return b"\xa5" + body + struct.pack("<H", crc_hqx(body, 0xFFFF))


def messages(data, kind, layout):
    size = layout.size
    start = 0
    while (start := data.find(bytes([0xA5, kind, size]), start)) >= 0:
        body, crc = data[start + 1:start + 3 + size], data[start + 3 + size:start + 5 + size]
        if len(crc) == 2 and struct.unpack("<H", crc)[0] == crc_hqx(body, 0xFFFF):
            yield layout.unpack(body[2:])
            start += size + 5
        else:
            start += 1


def integrate(states):
    """Yalnızca tekerleklerden odometri; tamr_base'deki ölçülerin robotla uyuştuğunu gösterir."""
    x = y = yaw = 0.0
    meters_per_tick = math.tau / TICKS_PER_REV * WHEEL_RADIUS
    for before, after in pairwise(states):
        left, right = ((after[i] - before[i]) * meters_per_tick for i in (1, 2))
        turn = (right - left) / WHEEL_SEPARATION
        x += (left + right) / 2.0 * math.cos(yaw + turn / 2.0)
        y += (left + right) / 2.0 * math.sin(yaw + turn / 2.0)
        yaw += turn
    return x, y, yaw


def run(folder, sequence):
    """(süre, doğrusal, açısal) dizisini sürer; süre boyunca komut yoksa hız None'dır. Dizide
    işlev varsa o anda, seri portla çağrılır.

    Her adımın gerçek (x, y, yaw) konumunu, kartın ölçüm ve durum iletilerini döndürür.
    """
    serial = folder / "mcu"
    urdf = folder / "tamr.urdf"
    urdf.write_text(xacro.process_file(str(MODEL), mappings={
        "mcu_port": str(serial),
        "mcu_config": str(share("tamr_firmware") / "gazebo" / "halzebo.yaml")}).toxml())
    world = folder / "world.sdf"
    world.write_text(WORLD.format(urdf=urdf))
    fixture = TestFixture(str(world))
    poses = []

    def record(_info, ecm):
        model = Model(World(world_entity(ecm)).model_by_name(ecm, "tamr"))
        pose = Link(model.link_by_name(ecm, "base_footprint")).world_pose(ecm)
        poses.append((pose.x(), pose.y(), pose.yaw()))

    fixture.on_post_update(record)
    fixture.finalize()
    server = fixture.server()
    server.run(True, 200, False)    # robot yere otursun

    port = os.open(serial, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    received = b""
    try:
        for part in sequence:
            if callable(part):
                part(port)
                continue
            duration, linear, angular = part
            for _ in range(round(duration / COMMAND_PERIOD)):
                if linear is not None:
                    os.write(port, velocity_frame(linear, angular))
                    time.sleep(0.002)    # çekirdek baytları portun öbür ucuna geçirsin
                server.run(True, round(COMMAND_PERIOD * 1000), False)
                try:
                    received += os.read(port, 65536)
                except BlockingIOError:
                    pass
    finally:
        os.close(port)
    return (poses, list(messages(received, 0x10, STATE)),
            list(messages(received, 0x11, STATUS)))


# Düz git, yerinde dön, yay çiz, dur
ROUTE = [(3.0, 0.5, 0.0), (2.0, 0.0, 0.8), (3.0, 0.4, 0.4), (1.0, 0.0, 0.0)]


def test_drives_and_measurements_match_ground_truth(tmp_path):
    poses, states, statuses = run(tmp_path, ROUTE)
    x, y, yaw = poses[-1]
    # İvme sınırsız bir robotun varacağı yer: 1.5 m düz, sonra 1 m yarıçaplı yay
    turned, final = 0.8 * 2.0, 0.8 * 2.0 + 0.4 * 3.0
    ideal_x = 0.5 * 3.0 + math.sin(final) - math.sin(turned)
    ideal_y = math.cos(turned) - math.cos(final)
    assert math.hypot(x - ideal_x, y - ideal_y) < 0.1
    assert yaw == pytest.approx(final, abs=0.05)

    odom_x, odom_y, odom_yaw = integrate(states)
    assert math.hypot(odom_x - x, odom_y - y) < 0.01
    assert abs(math.remainder(odom_yaw - yaw, math.tau)) < 0.01
    # Jiroskop da aynı dönüşü ölçer; duran robotta ivmeölçer yalnızca yerçekimini görür
    gyro_yaw = sum((after[0] - before[0]) * 1e-6 * (before[7] + after[7]) / 2.0
                   for before, after in pairwise(states))
    assert gyro_yaw == pytest.approx(yaw, abs=0.01)
    assert states[-1][3:5] == pytest.approx((0.0, 0.0), abs=0.05)
    assert states[-1][8:11] == pytest.approx((0.0, 0.0, 9.8), abs=0.05)

    # Ölçümler 50 Hz'de, kaymadan gelir; IMU dahil her şey çalışıyor
    gaps = [after[0] - before[0] for before, after in pairwise(states)]
    assert min(gaps) > 19900 and max(gaps) < 20100
    assert {status[1:] for status in statuses} == {(0, 0)}


def test_same_commands_give_bit_identical_runs(tmp_path):
    identical = run(tmp_path, ROUTE) == run(tmp_path, ROUTE)
    assert identical


def test_stops_when_commands_stop(tmp_path):
    poses, _, statuses = run(tmp_path, [(2.0, 0.5, 0.0), (1.5, None, None)])
    assert poses[2200][0] > 0.7
    # Son komut 2.15. saniyede; zaman aşımı 0.6 s, duruş 0.2 s kadar sürer
    assert math.dist(poses[3100][:2], poses[-1][:2]) < 0.002
    assert statuses[-1][1] == COMMAND_TIMEOUT


def test_emergency_stop_button_overrides_commands(tmp_path):
    button = Node().advertise("/tamr/estop", Boolean)

    def press(_port):
        button.publish(Boolean(data=True))
        time.sleep(0.2)    # Gazebo'nun iş parçacığı iletiyi alsın

    poses, _, statuses = run(tmp_path, [(2.0, 0.5, 0.0), press, (1.5, 0.5, 0.0)])
    assert poses[2200][0] > 0.7
    # PWM kesilince motorlar kendi zıt EMK'larıyla frenler, bu bir saniye sürer
    assert math.dist(poses[3200][:2], poses[-1][:2]) < 0.002
    assert statuses[-1][1] == ESTOP


def test_ignores_corrupt_commands(tmp_path):
    def send_corrupt(port):
        frame = bytearray(velocity_frame(0.5, 0.0))
        frame[4] ^= 1
        os.write(port, frame)

    poses, _, statuses = run(tmp_path, [(0.5, 0.0, 0.0), send_corrupt, (0.5, 0.0, 0.0)])
    assert math.dist(poses[200][:2], poses[-1][:2]) < 0.002
    assert statuses[-1][1:] == (0, 1)
