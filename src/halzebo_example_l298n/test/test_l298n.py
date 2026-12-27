"""l298n.cpp'yi Gazebo'da, penceresiz dener: kol iki yönde de hedefe gider; sürücü veri sayfasındaki
gibi serbest bırakır ve frenler."""

import os
from pathlib import Path
import re

from gz.sim8 import Joint, Model, TestFixture, World, world_entity
import pytest

GAZEBO = Path(__file__).parents[1] / "gazebo"


def run(folder, steps, pins=None, **changes):
    """Örneğin dünyasını, YAML'ın `changes` ile, sürücünün `pins` ile değişmiş hâliyle çalıştırır. Kolun her fizik
    adımındaki açılarını ve hızlarını döndürür."""
    lines = (GAZEBO / "halzebo.yaml").read_text(encoding="utf-8").splitlines()
    for key, value in changes.items():
        lines = [f"{key}: {value}" if line.startswith(f"{key}:") else line for line in lines]
    (folder / "halzebo.yaml").write_text("\n".join(lines), encoding="utf-8")
    sdf = (GAZEBO / "arm.sdf").read_text(encoding="utf-8")
    for name, pin in (pins or {}).items():
        sdf, count = re.subn(f"<{name}>.*</{name}>", f"<{name}>{pin}</{name}>", sdf)
        assert count == 1
    world = folder / "arm.sdf"
    world.write_text(sdf, encoding="utf-8")

    angles, speeds = [], []
    fixture = TestFixture(str(world))

    def joint(ecm):
        model = Model(World(world_entity(ecm)).model_by_name(ecm, "arm"))
        return Joint(model.joint_by_name(ecm, "arm_joint"))

    def enable(info, ecm):
        joint(ecm).enable_position_check(ecm)
        joint(ecm).enable_velocity_check(ecm)

    def record(info, ecm):
        angles.append((joint(ecm).position(ecm) or [0.0])[0])
        speeds.append((joint(ecm).velocity(ecm) or [0.0])[0])

    fixture.on_pre_update(enable)
    fixture.on_post_update(record)
    fixture.finalize()
    fixture.server().run(True, steps, False)
    return angles, speeds


# 10000: kod 10 fizik adımında bir çalışır, motor yine her adımda sürülmelidir
@pytest.mark.parametrize("period_us", [1000, 10000])
def test_arm_reaches_both_targets(tmp_path, period_us):
    angles, _ = run(tmp_path, 5900, period_us=period_us)

    assert angles[2900] == pytest.approx(1.0, abs=0.02)
    assert angles[5899] == pytest.approx(-1.0, abs=0.02)
    assert max(angles) < 1.1
    assert min(angles) > -1.1


# Kablolama model dosyasındadır: IN1 ile IN2 orada yer değiştirince, derlemeden, motor ters döner
@pytest.mark.parametrize("pins, direction", [({}, 1), ({"in1": 6, "in2": 5}, -1)])
def test_low_enable_coasts_and_equal_inputs_brake(tmp_path, pins, direction):
    _, speeds = run(tmp_path, 900, pins, app=os.environ["COAST_APP"])

    assert speeds[295] == pytest.approx(3.0 * direction, abs=0.1)  # yarım gerilim, yüksüz hızın yarısı
    assert speeds[595] == pytest.approx(speeds[310], rel=1e-3)  # serbest: hız değişmez
    assert speeds[899] == pytest.approx(0.0, abs=0.05)
