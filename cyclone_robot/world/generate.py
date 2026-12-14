"""Génère mondes, masques Nav2, carte vraie et modèle robot à partir de config/scenario.yaml."""
from ..common import scenario
from ..common.paths import SOURCE
from . import masks, robot_model
from .decor import District

PLUGINS = [('physics', 'Physics', ''), ('user-commands', 'UserCommands', ''),
           ('scene-broadcaster', 'SceneBroadcaster', ''), ('imu', 'Imu', ''),
           ('sensors', 'Sensors', '<render_engine>ogre2</render_engine>')]


def world_sdf(district, after):
    """Monde complet. Les collisions viennent de scenario.yaml ; le décor ne fait qu'habiller."""
    plugins = ''.join(f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}">{extra}</plugin>'
                      for f, n, extra in PLUGINS)
    models = '\n'.join(m for m in district.models(after) if m)
    return ('<?xml version="1.0"?>\n<sdf version="1.9"><world name="quartier">'
            '<physics name="p" type="ignored"><max_step_size>0.004</max_step_size>'
            '<real_time_factor>1.0</real_time_factor></physics>' + plugins +
            district.scene_and_lights(after) + '\n' + models + '</world></sdf>\n')


def main(root=SOURCE):
    sc = scenario.load(root)
    district = District(sc, scenario.walls(sc), root)
    (root / 'worlds/avant.sdf').write_text(world_sdf(district, after=False))
    (root / 'worlds/apres.sdf').write_text(world_sdf(district, after=True))
    masks.write_all(sc, scenario.obstacles(sc, damaged=True), root)
    robot_model.write(root)
    print('Mondes, masques, carte vraie et modèle générés.')
