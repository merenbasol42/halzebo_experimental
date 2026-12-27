"""reader.ino'yu Gazebo'da, penceresiz çalıştırır: okunan açı, eklemin gerçek açısı olmalı."""

import math
import os

from gz.sim8 import Joint, Model, TestFixture, World, world_entity

SERIAL = "/tmp/halzebo-as5600-test"
SDF = f"""<sdf version="1.10"><world name="test">
  <physics name="1ms" type="ode"><max_step_size>0.001</max_step_size></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <model name="shaft">
    <joint name="fix" type="fixed"><parent>world</parent><child>base</child></joint>
    <link name="base"/>
    <link name="magnet"/>
    <joint name="shaft_joint" type="revolute">
      <parent>base</parent><child>magnet</child><axis><xyz>0 0 1</xyz></axis>
    </joint>
    <plugin filename="halzebo-system" name="halzebo::System">
      <app>{os.environ["READER_APP"]}</app>
      <period_us>1000</period_us>
      <serial>{SERIAL}</serial>
      <component type="As5600"><joint>shaft_joint</joint></component>
    </plugin>
  </model>
</world></sdf>"""


def test_reads_the_angle_of_the_joint(tmp_path):
    """Eklem 2 saniye ileri, 4 saniye geri döner: iki yönde de bir turu aşar, eksi açılara da iner."""
    world = tmp_path / "shaft.sdf"
    world.write_text(SDF)
    fixture = TestFixture(str(world))
    positions = []

    def joint(ecm):
        model = Model(World(world_entity(ecm)).model_by_name(ecm, "shaft"))
        return Joint(model.joint_by_name(ecm, "shaft_joint"))

    fixture.on_pre_update(
        lambda info, ecm: joint(ecm).set_velocity(ecm, [4.0 if info.iterations <= 2000 else -4.0]))
    fixture.on_post_update(lambda info, ecm: positions.append((joint(ecm).position(ecm) or [0.0])[0]))
    fixture.finalize()
    serial = os.open(SERIAL, os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
    fixture.server().run(True, 6000, False)
    lines = os.read(serial, 4096).decode().splitlines()[:-1]  # Sonuncusu yarım kalmış olabilir
    os.close(serial)

    assert max(positions) > math.tau and min(positions) < -math.tau
    assert len(lines) > 50
    for line in lines:
        _, ms, _, raw, _, angle, _, magnet = line.split()  # ms 101  ham 260  aci 260  miknatis 1
        expected = positions[int(ms)] / math.tau * 4096
        for value in (int(raw), int(angle)):
            assert 0 <= value < 4096
            # Fizik adımı ve okumanın süresi: 1 ms'de 2,6 birim döner
            assert abs((value - expected + 2048) % 4096 - 2048) < 8
        assert magnet == "1"
