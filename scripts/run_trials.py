#!/usr/bin/env python3
"""Essais automatiques (code : cyclone_robot/experiments/).

  run_trials.py trials        # 10 essais A + 10 essais B (monde après)
  run_trials.py cases         # cas limites pour A et B
  run_trials.py map           # construit la carte d'avant par SLAM
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cyclone_robot.experiments.plans import main  # noqa: E402

if __name__ == '__main__':
    main()
