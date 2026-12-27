"""arm.ino'yu Gazebo'da, penceresiz çalıştırır: kol, açısını yalnızca SPI'dan okuduğu potansiyometreden
bilerek hedefe gider."""

import os
from pathlib import Path

from gz.sim8 import Joint, Model, TestFixture, World, world_entity
import pytest

WORLD = Path(__file__).parents[1] / "gazebo" / "arm.sdf"
SERIAL = "/tmp/halzebo-spi"


def test_arm_reaches_the_angle_measured_by_the_potentiometer():
    angles = []
    fixture = TestFixture(str(WORLD))

    def joint(ecm):
        model = Model(World(world_entity(ecm)).model_by_name(ecm, "arm"))
        return Joint(model.joint_by_name(ecm, "arm_joint"))

    fixture.on_pre_update(lambda info, ecm: joint(ecm).enable_position_check(ecm))
    fixture.on_post_update(lambda info, ecm: angles.append((joint(ecm).position(ecm) or [0.0])[0]))
    fixture.finalize()
    serial = os.open(SERIAL, os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
    fixture.server().run(True, 6100, False)
    lines = os.read(serial, 4096).decode().splitlines()
    os.close(serial)

    assert angles[2950] == pytest.approx(1.0, abs=0.02)
    assert angles[5950] == pytest.approx(-1.0, abs=0.02)
    measured = [float(line.split()[3]) for line in lines]  # hedef 1.00  aci 1.00
    assert measured == pytest.approx([1.0, -1.0], abs=0.02)
