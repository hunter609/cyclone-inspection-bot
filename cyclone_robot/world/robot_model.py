"""Modèle Gazebo du robot : TurtleBot3 Waffle sans caméra, avec la pose vraie publiée."""
import re

from ..common.paths import SOURCE
from .decor.sdf import LIDAR_MASK

GROUND_TRUTH = ('<plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">'
                '<odom_topic>ground_truth</odom_topic><tf_topic>ground_truth_tf</tf_topic>'
                '<odom_frame>world</odom_frame><robot_base_frame>base_footprint</robot_base_frame>'
                '<odom_publish_frequency>20</odom_publish_frequency><dimensions>2</dimensions></plugin>')


def write(root=SOURCE):
    from pathlib import Path

    from ament_index_python.packages import get_package_share_directory
    src = Path(get_package_share_directory('turtlebot3_gazebo')) / 'models/turtlebot3_waffle/model.sdf'
    sdf = src.read_text()
    # caméra inutile ici et coûteuse à simuler
    sdf, n = re.subn(r'<sensor name="camera" type="camera">.*?</sensor>', '', sdf, flags=re.S)
    assert n == 1, 'capteur caméra introuvable'
    # le LiDAR ignore le décor (DECOR_FLAG) : il ne rend que les obstacles et les robots
    sdf, n = re.subn(r'(<sensor name="hls_lfcd_lds" type="gpu_lidar">.*?<lidar>)',
                     rf'\1<visibility_mask>{LIDAR_MASK}</visibility_mask>', sdf, flags=re.S)
    assert n == 1, 'LiDAR introuvable'
    (root / 'models/waffle_cyclone/model.sdf').write_text(sdf.replace('</model>', GROUND_TRUTH + '</model>'))
