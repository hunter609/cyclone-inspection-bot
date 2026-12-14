#!/usr/bin/env python3
"""Nœud ROS du superviseur de sûreté (code : cyclone_robot/safety/)."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if (ROOT / 'cyclone_robot' / '__init__.py').exists():   # lancé depuis les sources
    sys.path.insert(0, str(ROOT))

from cyclone_robot.safety.supervisor import main  # noqa: E402

if __name__ == '__main__':
    main()
