"""arm.ino'yu Gazebo'da, penceresiz çalıştırır: kol hedefe gider, LED hedefteyken yanar."""

from pathlib import Path
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.sim8 import Joint, Model, TestFixture, World, world_entity
from gz.transport13 import Node
import pytest

WORLD = Path(__file__).parents[1] / "gazebo" / "arm.sdf"


def test_arm_reaches_the_target_and_lights_the_led():
    angles, led = [], []
    fixture = TestFixture(str(WORLD))

    def joint(ecm):
        model = Model(World(world_entity(ecm)).model_by_name(ecm, "arm"))
        return Joint(model.joint_by_name(ecm, "arm_joint"))

    fixture.on_pre_update(lambda info, ecm: joint(ecm).enable_position_check(ecm))
    fixture.on_post_update(lambda info, ecm: angles.append((joint(ecm).position(ecm) or [0.0])[0]))
    fixture.finalize()
    node = Node()
    assert node.subscribe(Boolean, "/led", lambda message: led.append(message.data))

    fixture.server().run(True, 5900, False)

    assert angles[2900] == pytest.approx(1.0, abs=0.02)
    assert angles[5899] == pytest.approx(0.0, abs=0.02)
    assert max(angles) < 1.1
    deadline = time.monotonic() + 5.0  # iletiler başka iş parçacığından gelir
    while len(led) < 4 and time.monotonic() < deadline:
        time.sleep(0.01)
    assert led == [False, True, False, True]  # yolda, 1 rad'da, yolda, 0 rad'da
