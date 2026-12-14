#!/usr/bin/env python3
"""Nœud ROS relais du LiDAR : pannes injectées et filtre (code : cyclone_robot/safety/)."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if (ROOT / 'cyclone_robot' / '__init__.py').exists():   # lancé depuis les sources
    sys.path.insert(0, str(ROOT))

from cyclone_robot.safety.scan_relay import main  # noqa: E402

if __name__ == '__main__':
    main()
