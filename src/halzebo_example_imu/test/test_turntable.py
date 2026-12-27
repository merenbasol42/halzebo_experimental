"""turntable.ino'yu Gazebo'da, penceresiz çalıştırır: tablanın gerçek hızı, sketch'in hazır bir
MPU6050 kitaplığıyla ölçtüğü hızla aynı olmalı."""

import math
import os
from pathlib import Path

from gz.sim8 import Joint, Model, TestFixture, World, world_entity
import pytest

WORLD = Path(__file__).parents[1] / "gazebo" / "turntable.sdf"
SERIAL = "/tmp/halzebo-turntable"


def test_turntable_holds_the_speed_measured_by_the_gyroscope():
    speeds = []
    fixture = TestFixture(str(WORLD))

    def joint(ecm):
        model = Model(World(world_entity(ecm)).model_by_name(ecm, "turntable"))
        return Joint(model.joint_by_name(ecm, "table_joint"))

    fixture.on_pre_update(lambda info, ecm: joint(ecm).enable_velocity_check(ecm))
    fixture.on_post_update(lambda info, ecm: speeds.append((joint(ecm).velocity(ecm) or [0.0])[0]))
    fixture.finalize()
    serial = os.open(SERIAL, os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
    fixture.server().run(True, 5950, False)
    lines = os.read(serial, 4096).decode().splitlines()
    os.close(serial)

    assert math.degrees(speeds[2900]) == pytest.approx(90, abs=1)
    assert math.degrees(speeds[5900]) == pytest.approx(-90, abs=1)
    words = lines[-1].split()  # hedef -90.00  olculen -90.00  ivme z 1.00
    assert float(words[3]) == pytest.approx(-90, abs=1)
    assert float(words[6]) == pytest.approx(1, abs=0.01)
