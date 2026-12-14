#!/usr/bin/env python3
"""Résume results/raw/*.json en CSV et graphiques (code : cyclone_robot/experiments/)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cyclone_robot.experiments.analysis import main  # noqa: E402

if __name__ == '__main__':
    main()
