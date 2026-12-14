#!/usr/bin/env python3
"""Nœud ROS de la mission d'inspection (code : cyclone_robot/mission/)."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if (ROOT / 'cyclone_robot' / '__init__.py').exists():   # lancé depuis les sources
    sys.path.insert(0, str(ROOT))

from cyclone_robot.mission.node import main  # noqa: E402

if __name__ == '__main__':
    main()
