#!/usr/bin/env python3
"""Génère mondes, masques Nav2, carte vraie et modèle robot à partir de scenario.yaml."""
import re
from pathlib import Path

import numpy as np
import yaml

PKG = Path(__file__).resolve().parents[1]
SC = yaml.safe_load((PKG / 'config/scenario.yaml').read_text())
RES = 0.05


def box(name, x0, x1, y0, y1, h, color, collide=True, z=None):
    sx, sy = x1 - x0, y1 - y0
    z = h / 2 if z is None else z
    geom = f'<geometry><box><size>{sx:.3f} {sy:.3f} {h:.3f}</size></box></geometry>'
    col = f'<collision name="c">{geom}</collision>' if collide else ''
    return (f'<model name="{name}"><static>true</static><pose>{(x0+x1)/2:.3f} {(y0+y1)/2:.3f} {z:.3f} 0 0 0</pose>'
            f'<link name="l">{col}<visual name="v">{geom}<material><ambient>{color} 1</ambient>'
            f'<diffuse>{color} 1</diffuse></material></visual></link></model>')


def walls():
    x0, x1, y0, y1 = SC['bounds']
    t = 0.1
    return {'mur_ouest': [x0 - t, x0, y0, y1, 0.6], 'mur_est': [x1, x1 + t, y0, y1, 0.6],
            'mur_sud': [x0, x1, y0 - t, y0, 0.6], 'mur_nord': [x0, x1, y1, y1 + t, 0.6]}


def world(after):
    models = [box(n, *b, '0.45 0.45 0.45') for n, b in walls().items()]
    models += [box(n, *b, '0.75 0.55 0.35') for n, b in SC['buildings'].items()]
    for p in SC['pois'] + [{'name': 'base', 'x': 0.0, 'y': 0.0}]:
        x, y = p['x'], p['y']
        models.append(box(f"repere_{p['name']}", x - .12, x + .12, y - .12, y + .12, 0.002,
                          '0.1 0.8 0.1', collide=False, z=0.002))
    if after:
        models += [box(n, *b, '0.35 0.22 0.1') for n, b in SC['damage'].items()]
        models.append(box('zone_inondee', *SC['flood'], 0.001, '0.1 0.35 0.9', collide=False, z=0.001))
        models.append(box('zone_boueuse', *SC['mud'], 0.001, '0.45 0.3 0.1', collide=False, z=0.001))
    plugins = ''.join(
        f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}">{extra}</plugin>'
        for f, n, extra in [('physics', 'Physics', ''), ('user-commands', 'UserCommands', ''),
                            ('scene-broadcaster', 'SceneBroadcaster', ''), ('imu', 'Imu', ''),
                            ('sensors', 'Sensors', '<render_engine>ogre2</render_engine>')])
    ground = ('<model name="sol"><static>true</static><link name="l"><collision name="c"><geometry>'
              '<plane><normal>0 0 1</normal><size>30 30</size></plane></geometry></collision>'
              '<visual name="v"><geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>'
              '<material><ambient>0.7 0.7 0.7 1</ambient><diffuse>0.7 0.7 0.7 1</diffuse></material>'
              '</visual></link></model>')
    return ('<?xml version="1.0"?>\n<sdf version="1.8"><world name="quartier">'
            '<physics name="p" type="ignored"><max_step_size>0.004</max_step_size>'
            '<real_time_factor>1.0</real_time_factor></physics>' + plugins +
            '<light type="directional" name="soleil"><pose>0 0 10 0 0 0</pose>'
            '<diffuse>0.8 0.8 0.8 1</diffuse><direction>-0.5 0.1 -0.9</direction></light>' +
            ground + '\n'.join(models) + '</world></sdf>\n')


def grid_spec():
    x0, x1, y0, y1 = SC['bounds']
    ox, oy = x0 - 0.3, y0 - 0.3
    return ox, oy, int(round((x1 + 0.3 - ox) / RES)), int(round((y1 + 0.3 - oy) / RES))


def raster(rects):
    """Masque booléen [ligne=y croissant, colonne=x] des cellules couvertes."""
    ox, oy, w, h = grid_spec()
    xs = ox + (np.arange(w) + 0.5) * RES
    ys = oy + (np.arange(h) + 0.5) * RES
    m = np.zeros((h, w), bool)
    for r in rects:
        m |= np.outer((ys >= r[2]) & (ys <= r[3]), (xs >= r[0]) & (xs <= r[1]))
    return m


def save_map(name, img, mode='trinary'):
    ox, oy, w, h = grid_spec()
    with open(PKG / f'maps/{name}.pgm', 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode())
        f.write(np.flipud(img).astype(np.uint8).tobytes())
    meta = {'image': f'{name}.pgm', 'mode': mode, 'resolution': RES,
            'origin': [round(ox, 3), round(oy, 3), 0.0], 'negate': 0,
            'occupied_thresh': 0.65, 'free_thresh': 0.196 if mode == 'trinary' else 0.0}
    (PKG / f'maps/{name}.yaml').write_text(yaml.safe_dump(meta, sort_keys=False))


def robot_model():
    from ament_index_python.packages import get_package_share_directory
    src = Path(get_package_share_directory('turtlebot3_gazebo')) / 'models/turtlebot3_waffle/model.sdf'
    sdf = src.read_text()
    # caméra inutile ici et coûteuse à simuler
    sdf, n = re.subn(r'<sensor name="camera" type="camera">.*?</sensor>', '', sdf, flags=re.S)
    assert n == 1, 'capteur caméra introuvable'
    truth = ('<plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">'
             '<odom_topic>ground_truth</odom_topic><tf_topic>ground_truth_tf</tf_topic>'
             '<odom_frame>world</odom_frame><robot_base_frame>base_footprint</robot_base_frame>'
             '<odom_publish_frequency>20</odom_publish_frequency><dimensions>2</dimensions></plugin>')
    sdf = sdf.replace('</model>', truth + '</model>')
    (PKG / 'models/waffle_cyclone/model.sdf').write_text(sdf)


def main():
    (PKG / 'worlds/avant.sdf').write_text(world(False))
    (PKG / 'worlds/apres.sdf').write_text(world(True))
    occ = list(walls().values()) + list(SC['buildings'].values()) + list(SC['damage'].values())
    save_map('verite_apres', np.where(raster(occ), 0, 254))
    save_map('keepout_mask', np.where(raster([SC['flood']]), 0, 254))
    # mode scale : valeur d'occupation = pourcentage de la vitesse maximale
    pct = SC['mud_speed_percent']
    save_map('speed_mask', np.where(raster([SC['mud']]), round(255 * (1 - pct / 100)), 255), mode='scale')
    robot_model()
    print('Mondes, masques, carte vraie et modèle générés.')


if __name__ == '__main__':
    main()
