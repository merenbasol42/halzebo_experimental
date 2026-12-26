"""Kasva'nın MCU kodu Gazebo'da: seri porttan komut verilir, gerçek konum ile MCU'nun
odometrisi karşılaştırılır.

ROS düğümü ve pencere yoktur. Gazebo testin içinde adım adım ilerletildiği için komutlar hep
aynı simülasyon anında ulaşır; sonuç bilgisayarın hızına bağlı değildir.
"""

from binascii import crc_hqx
import math
import os
from pathlib import Path
import struct
import sys
import time

from ament_index_python.packages import get_package_share_directory
import gz.math7  # noqa: F401  world_pose'un döndürdüğü tip burada tanımlı
from gz.sim8 import Link, Model, TestFixture, World, world_entity
import pytest

PACKAGE = Path(__file__).parents[1]
sys.path.insert(0, str(PACKAGE / "scripts"))
from kasva_urdf import kasva_urdf  # noqa: E402

WORLD = """<?xml version="1.0"?>
<sdf version="1.10"><world name="test">
  <physics name="1ms" type="ode">
    <max_step_size>0.001</max_step_size><real_time_factor>0</real_time_factor>
  </physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <model name="ground"><static>true</static><link name="link"><collision name="collision">
    <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
  </collision></link></model>
  <include><uri>file://{urdf}</uri><name>kasva</name><pose>0 0 0.01 0 0 0</pose></include>
</world></sdf>"""

# Kasva'nın görsel modelleri: package://kasva_description/...
os.environ["GZ_SIM_RESOURCE_PATH"] = str(
    Path(get_package_share_directory("kasva_description")).parent)

COMMAND_PERIOD = 0.05
ODOMETRY = struct.Struct("<I5f")


def velocity_frame(linear, angular):
    body = struct.pack("<BBff", 1, 8, linear, angular)
    return b"\xa5" + body + struct.pack("<H", crc_hqx(body, 0xFFFF))


def odometry_messages(data):
    size = ODOMETRY.size
    start = 0
    while (start := data.find(bytes([0xA5, 2, size]), start)) >= 0:
        body, crc = data[start + 1:start + 3 + size], data[start + 3 + size:start + 5 + size]
        if len(crc) == 2 and struct.unpack("<H", crc)[0] == crc_hqx(body, 0xFFFF):
            yield ODOMETRY.unpack(body[2:])
            start += size + 5
        else:
            start += 1


def run(folder, sequence):
    """(süre, doğrusal, açısal) dizisini sürer; süre boyunca komut yoksa hız None'dır.

    Her adımın gerçek (x, y, yaw) konumunu ve MCU'nun odometri iletilerini döndürür.
    """
    serial = folder / "mcu"
    urdf = folder / "kasva.urdf"
    urdf.write_text(kasva_urdf(serial, PACKAGE / "config" / "halzebo.yaml"))
    world = folder / "world.sdf"
    world.write_text(WORLD.format(urdf=urdf))
    fixture = TestFixture(str(world))
    poses = []

    def record(_info, ecm):
        model = Model(World(world_entity(ecm)).model_by_name(ecm, "kasva"))
        pose = Link(model.link_by_name(ecm, "base_footprint")).world_pose(ecm)
        poses.append((pose.x(), pose.y(), pose.yaw()))

    fixture.on_post_update(record)
    fixture.finalize()
    server = fixture.server()
    server.run(True, 200, False)    # robot yere otursun

    port = os.open(serial, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    received = b""
    try:
        for duration, linear, angular in sequence:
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
    return poses, list(odometry_messages(received))


# Düz git, yerinde dön, yay çiz, dur
ROUTE = [(3.0, 0.5, 0.0), (2.0, 0.0, 0.8), (3.0, 0.4, 0.4), (1.0, 0.0, 0.0)]


def test_drives_and_odometry_matches_ground_truth(tmp_path):
    poses, odometry = run(tmp_path, ROUTE)
    x, y, yaw = poses[-1]
    # İvme sınırsız bir robotun varacağı yer: 1.5 m düz, sonra 1 m yarıçaplı yay
    turned, final = 0.8 * 2.0, 0.8 * 2.0 + 0.4 * 3.0
    ideal_x = 0.5 * 3.0 + math.sin(final) - math.sin(turned)
    ideal_y = math.cos(turned) - math.cos(final)
    assert math.hypot(x - ideal_x, y - ideal_y) < 0.1
    assert yaw == pytest.approx(final, abs=0.05)
    _, odom_x, odom_y, odom_yaw, linear, angular = odometry[-1]
    assert math.hypot(odom_x - x, odom_y - y) < 0.01
    assert abs(math.remainder(odom_yaw - yaw, math.tau)) < 0.01
    assert (linear, angular) == pytest.approx((0.0, 0.0), abs=0.01)


def test_same_commands_give_bit_identical_runs(tmp_path):
    identical = run(tmp_path, ROUTE) == run(tmp_path, ROUTE)
    assert identical


def test_stops_when_commands_stop(tmp_path):
    poses, _ = run(tmp_path, [(2.0, 0.5, 0.0), (1.5, None, None)])
    assert poses[2200][0] > 0.7
    # Son komut 2.15. saniyede; zaman aşımı 0.6 s, duruş 0.2 s kadar sürer
    assert math.dist(poses[3100][:2], poses[-1][:2]) < 0.002
