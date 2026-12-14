"""Les tests utilisent le paquet des sources (cyclone_robot/), installé ou non."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
