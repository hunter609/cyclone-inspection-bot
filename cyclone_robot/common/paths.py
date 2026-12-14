"""Emplacements du paquet.

SOURCE : le dépôt (outils lancés depuis les sources : génération, essais, analyse).
share() : le dossier installé par colcon (nœuds ROS), ou les sources à défaut.
"""
from pathlib import Path

SOURCE = Path(__file__).resolve().parents[2]


def share():
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('cyclone_robot'))
    except (ImportError, LookupError):
        return SOURCE
