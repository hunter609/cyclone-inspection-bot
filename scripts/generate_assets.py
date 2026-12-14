#!/usr/bin/env python3
"""Génère mondes, masques, carte vraie et modèle depuis config/scenario.yaml (code : cyclone_robot/world/)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cyclone_robot.world.generate import main  # noqa: E402

if __name__ == '__main__':
    main()
