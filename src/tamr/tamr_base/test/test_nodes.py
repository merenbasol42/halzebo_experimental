"""Sürücü ve odometri düğümleri, ucunda bu testin MCU gibi konuştuğu sanal bir seri portla."""

from binascii import crc_hqx
import math
import os
from pathlib import Path
import struct
import subprocess
import time
import tty

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import pytest
import rclpy
from sensor_msgs.msg import Imu, JointState

CONFIG = Path(__file__).parents[1] / "config" / "base.yaml"
WHEEL_RADIUS, WHEEL_SEPARATION, TICKS_PER_REV = 0.07, 0.32, 40000


def frame(kind, payload):
    body = bytes([kind, len(payload)]) + payload
    return b"\xa5" + body + struct.pack("<H", crc_hqx(body, 0xFFFF))


class FakeMcu:
    """Verilen hızla kusursuz sürülen robot; her adımda 20 ms ilerler."""

    def __init__(self):
        self.fd, self.edge = os.openpty()
        tty.setraw(self.edge)
        os.set_blocking(self.fd, False)
        self.port = os.ttyname(self.edge)
        self.time_us = 0
        self.angles = [0.0, 0.0]
        self.flags = 0

    def step(self, linear=0.0, angular=0.0):
        turn = angular * WHEEL_SEPARATION / 2.0
        speeds = [(linear - turn) / WHEEL_RADIUS, (linear + turn) / WHEEL_RADIUS]
        self.angles = [a + s * 0.02 for a, s in zip(self.angles, speeds)]
        self.time_us += 20000
        ticks = [round(a / math.tau * TICKS_PER_REV) for a in self.angles]
        os.write(self.fd, frame(0x10, struct.pack(
            "<I2i2f3f3f", self.time_us, *ticks, *speeds, 0.0, 0.0, angular, 0.0, 0.0, 9.8)))
        if self.time_us % 200000 == 0:
            os.write(self.fd, frame(0x11, struct.pack("<BBH", 2, self.flags, 0)))

    def restart(self):
        self.time_us = 0
        self.angles = [0.0, 0.0]

    def received(self):
        try:
            return os.read(self.fd, 4096)
        except BlockingIOError:
            return b""


@pytest.fixture
def robot():
    mcu = FakeMcu()
    arguments = ["--ros-args", "--params-file", str(CONFIG)]
    processes = [
        subprocess.Popen([os.environ["BASE_DRIVER"], *arguments, "-p", f"port:={mcu.port}"]),
        subprocess.Popen([os.environ["ODOMETRY"], *arguments]),
    ]
    rclpy.init()
    node = rclpy.create_node("test")
    last = {}
    for kind, topic in ((JointState, "joint_states"), (Imu, "imu/data_raw"), (Odometry, "odom")):
        node.create_subscription(
            kind, topic, lambda message, topic=topic: last.update({topic: message}), 10)
    node.cmd_vel = node.create_publisher(Twist, "cmd_vel", 1)

    started = time.monotonic()
    steps = 0

    def drive(seconds, linear=0.0, angular=0.0):
        nonlocal steps
        for _ in range(round(seconds / 0.02)):
            mcu.step(linear, angular)
            # Başlangıca göre: gecikmeler birikip MCU'nun saatini yavaşlatmasın
            steps += 1
            while (left := started + steps * 0.02 - time.monotonic()) > 0:
                rclpy.spin_once(node, timeout_sec=left)

    deadline = time.monotonic() + 20
    while "odom" not in last or not node.cmd_vel.get_subscription_count():
        assert time.monotonic() < deadline, "düğümler açılmadı"
        drive(0.1)
    yield mcu, node, last, drive
    node.destroy_node()
    rclpy.shutdown()
    for process in processes:
        process.terminate()
        assert process.wait(10) == 0
    os.close(mcu.fd)
    os.close(mcu.edge)


def pose(odom):
    position, rotation = odom.pose.pose.position, odom.pose.pose.orientation
    return position.x, position.y, 2.0 * math.atan2(rotation.z, rotation.w)


def test_publishes_measurements_and_computes_odometry(robot):
    mcu, _, last, drive = robot
    drive(2.0, linear=0.5)
    drive(2.0, angular=math.pi / 4.0)
    drive(1.0, linear=0.5)
    drive(0.2)
    assert pose(last["odom"]) == pytest.approx((1.0, 0.5, math.pi / 2.0), abs=0.02)
    assert last["odom"].header.frame_id == "odom"
    assert last["odom"].child_frame_id == "base_footprint"
    joints = last["joint_states"]
    assert joints.name == ["wheel_left_joint", "wheel_right_joint"]
    assert list(joints.position) == pytest.approx(mcu.angles, abs=0.01)
    assert last["imu/data_raw"].linear_acceleration.z == pytest.approx(9.8, abs=0.01)


def test_does_not_publish_the_imu_when_the_mcu_cannot_read_it(robot):
    mcu, _, last, drive = robot
    mcu.flags = 4  # STATUS_IMU_MISSING
    drive(0.5)
    last.clear()
    drive(0.3)
    assert "joint_states" in last and "imu/data_raw" not in last
    mcu.flags = 0
    drive(0.5)
    assert "imu/data_raw" in last


def test_sends_cmd_vel_to_the_mcu(robot):
    mcu, node, _, drive = robot
    twist = Twist()
    twist.linear.x, twist.angular.z = 0.5, -1.0
    node.cmd_vel.publish(twist)
    drive(0.3)
    assert mcu.received() == frame(0x01, struct.pack("<ff", 0.5, -1.0))


def test_odometry_does_not_jump_when_the_mcu_restarts(robot):
    mcu, _, last, drive = robot
    drive(1.0, linear=0.5)
    drive(0.2)
    before = pose(last["odom"])
    mcu.restart()
    drive(0.5)
    assert pose(last["odom"]) == pytest.approx(before, abs=0.001)
    drive(1.0, linear=0.5)
    drive(0.2)
    assert pose(last["odom"])[0] == pytest.approx(before[0] + 0.5, abs=0.02)
