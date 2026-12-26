#!/usr/bin/env python3
"""Kasva'nın URDF'ini, tekerlekleri Halzebo sürecek hâlde yazdırır.

kasva_description'daki robota dokunmaz: DiffDrive eklentisini çıkarır, yerine Halzebo'yu
koyar, kalan her şeyi olduğu gibi bırakır.

    ros2 run kasva_halzebo kasva_urdf.py --serial /tmp/kasva-mcu
"""

import argparse
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
import xacro

DIFF_DRIVE = "gz::sim::systems::DiffDrive"


def kasva_urdf(serial, config=None):
    """serial: Halzebo'nun açacağı seri portun yolu. config: verilmezse paketinki."""
    share = Path(get_package_share_directory("kasva_description"))
    document = xacro.process_file(str(share / "urdf" / "kasva.urdf.xacro"))

    diff_drives = [
        plugin for plugin in document.getElementsByTagName("plugin")
        if plugin.getAttribute("name") == DIFF_DRIVE]
    if len(diff_drives) != 1:
        raise RuntimeError(
            f"Kasva'nın URDF'inde bir tane {DIFF_DRIVE} bekleniyordu, {len(diff_drives)} "
            "tane bulundu. kasva_description değişmiş; kasva_urdf.py güncellenmeli.")

    halzebo = document.createElement("plugin")
    halzebo.setAttribute("filename", "halzebo-system")
    halzebo.setAttribute("name", "halzebo::System")
    if config is None:
        config = Path(get_package_share_directory("kasva_halzebo")) / "config" / "halzebo.yaml"
    for name, value in (("config", config), ("serial", serial)):
        element = halzebo.appendChild(document.createElement(name))
        element.appendChild(document.createTextNode(str(value)))
    diff_drives[0].parentNode.replaceChild(halzebo, diff_drives[0])
    return document.toprettyxml(indent="  ")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--serial", required=True, help="Halzebo'nun açacağı seri portun yolu")
    parser.add_argument("--config", help="halzebo.yaml yerine kullanılacak dosya")
    args = parser.parse_args()
    sys.stdout.write(kasva_urdf(args.serial, args.config))


if __name__ == "__main__":
    main()
