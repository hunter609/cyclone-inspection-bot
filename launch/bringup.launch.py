"""Commande unique : simulation + localisation (A ou B) + Nav2 + sûreté (+ mission)."""
import math
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def sensor_rendering_env(mode):
    """Rendu OpenGL du serveur Gazebo (capteurs, sans fenêtre).

    Sous WSL2, le pilote GPU d3d12 affiche bien les fenêtres, mais le LiDAR GPU relit chaque
    balayage du GPU vers le CPU à travers la virtualisation : mesuré 0,03 x temps réel contre
    0,5 x en rendu logiciel (llvmpipe) sur Intel Iris Xe. Par défaut ('cpu'), le serveur est donc
    rendu par le CPU ; RViz et l'interface Gazebo gardent le pilote choisi par l'utilisateur.
    'herite' laisse l'environnement tel quel (machine Linux native avec un vrai GPU)."""
    if mode == 'cpu':
        return {'GALLIUM_DRIVER': 'llvmpipe', 'LIBGL_ALWAYS_SOFTWARE': '1'}
    if mode == 'gpu':
        return {'GALLIUM_DRIVER': 'd3d12'} if os.path.exists('/dev/dxg') else {}
    assert mode == 'herite', "rendu_capteurs doit valoir cpu, gpu ou herite"
    return {}


GUI_WAIT = 300   # s : au-delà, la simulation démarre même sans fenêtre Gazebo


def wait_for_gui():
    """La fenêtre Gazebo met de 20 s à 2 min à charger le quartier (1 400 visuels, textures).
    La simulation tourne déjà (RViz affiche robot, LiDAR et carte), mais la mission n'est lancée
    qu'une fois la fenêtre prête, quand elle publie /gui/camera/pose : le robot reste à la base
    jusque-là et les deux fenêtres montrent la même chose. Les mesures n'en dépendent pas."""
    script = (
        'echo "[cyclone] mission en attente de la fenêtre Gazebo (chargement du quartier)..."; '
        f'timeout {GUI_WAIT} gz topic -e -n 1 -t /gui/camera/pose > /dev/null 2>&1; '
        'echo "[cyclone] fenêtre Gazebo prête : départ de la mission"')
    return ExecuteProcess(cmd=['bash', '-c', script], output='screen')


def kill_stale_simulations():
    """Après un Ctrl+C, le serveur `gz sim` (lancé par le script ruby `gz`) survit souvent au
    lancement. Au lancement suivant, deux simulations du même monde partagent alors la même
    partition Gazebo : la fenêtre, l'apparition du robot et /clock peuvent viser l'ancienne, et
    plus rien ne marche (pas d'odom, fenêtres vides). Deux simulations ne peuvent pas coexister
    sur une partition : on supprime donc les `gz sim` restants de la même partition."""
    import signal
    me = os.environ.get('GZ_PARTITION', '')
    killed = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            cmd = open(f'/proc/{pid}/cmdline', 'rb').read().split(b'\0')
            if not (len(cmd) > 2 and b'gz' in cmd[1] and cmd[2] == b'sim') and b'gz sim' not in cmd[0]:
                continue
            env = dict(v.split(b'=', 1) for v in open(f'/proc/{pid}/environ', 'rb').read().split(b'\0') if b'=' in v)
            if env.get(b'GZ_PARTITION', b'').decode() == me and os.getuid() == os.stat(f'/proc/{pid}').st_uid:
                os.kill(int(pid), signal.SIGKILL)
                killed.append(pid)
        except (OSError, ValueError):
            continue
    if killed:
        print(f'[cyclone] ancienne simulation Gazebo encore active, arrêtée (pid {", ".join(killed)})')


def setup(context):
    kill_stale_simulations()
    get = lambda k: context.launch_configurations[k]
    share = get_package_share_directory('cyclone_robot')
    tb3 = get_package_share_directory('turtlebot3_gazebo')
    arch = get('arch').upper()
    assert arch in ('A', 'B'), 'arch doit valoir A ou B'
    x, y, yaw = float(get('x')), float(get('y')), float(get('yaw'))
    sim_time = {'use_sim_time': True}
    cfg = lambda f: os.path.join(share, 'config', f)
    mapfile = lambda f: os.path.join(share, 'maps', f)

    params = yaml.safe_load(open(cfg('nav2.yaml')))
    amcl = yaml.safe_load(open(cfg('amcl.yaml')))
    amcl['amcl']['ros__parameters']['initial_pose'] = {'x': x, 'y': y, 'z': 0.0, 'yaw': yaw}
    params.update(amcl)
    if get('world') == 'avant':      # avant le cyclone : ni eau ni boue
        for c in ('local_costmap', 'global_costmap'):
            del params[c][c]['ros__parameters']['filters']
    tmp = tempfile.mkdtemp(prefix='cyclone_')
    if arch == 'A':                 # carte complète connue : la carte de coûts prend sa taille
        params['global_costmap']['global_costmap']['ros__parameters']['rolling_window'] = False
    nav_file = os.path.join(tmp, 'nav2.yaml')
    yaml.safe_dump(params, open(nav_file, 'w'))
    # Le départ est un point connu : l'EKF y est initialisé, donc odom (puis la carte SLAM
    # de B) coïncide avec le repère du quartier, où sont définis les points et les zones.
    ekf = yaml.safe_load(open(cfg('ekf.yaml')))
    ekf['ekf_filter_node']['ros__parameters']['initial_state'] = [x, y, 0.0, 0.0, 0.0, yaw] + [0.0] * 9
    ekf_file = os.path.join(tmp, 'ekf.yaml')
    yaml.safe_dump(ekf, open(ekf_file, 'w'))

    def node(package, executable, name=None, parameters=(), **kw):
        return Node(package=package, executable=executable, name=name, output='screen',
                    parameters=[*parameters, sim_time], **kw)

    def manager(name, nodes):
        return node('nav2_lifecycle_manager', 'lifecycle_manager', name,
                    [{'autostart': True, 'node_names': nodes, 'bond_timeout': 20.0}])

    urdf = open(os.path.join(tb3, 'urdf', 'turtlebot3_waffle.urdf')).read().replace('${namespace}', '')
    world = os.path.join(share, 'worlds', get('world') + '.sdf')
    gui = get('gui') == 'true'
    actions = [
        # UDP plutôt que mémoire partagée : évite les blocages DDS après un arrêt brutal
        SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4'),
        # modèles du TurtleBot3 + textures et toits du quartier (model://quartier)
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join(
            [os.path.join(tb3, 'models'), os.path.join(share, 'models')])),
        ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', '--headless-rendering', '-v', '1', world], output='screen',
                       additional_env=sensor_rendering_env(get('rendu_capteurs'))),
        node('ros_gz_sim', 'create', parameters=[], arguments=[
            '-name', 'robot', '-file', os.path.join(share, 'models', 'waffle_cyclone', 'model.sdf'),
            '-x', str(x), '-y', str(y), '-z', '0.01', '-Y', str(yaw)]),
        node('ros_gz_bridge', 'parameter_bridge', parameters=[{'config_file': cfg('bridge.yaml')}]),
        node('robot_state_publisher', 'robot_state_publisher', parameters=[{'robot_description': urdf}]),
        node('robot_localization', 'ekf_node', 'ekf_filter_node', [ekf_file]),
        node('cyclone_robot', 'scan_injector.py', 'scan_injector', [{'filter': get('filtre_lidar') == 'true'}]),
        node('cyclone_robot', 'safety_supervisor.py', 'safety_supervisor', [{'arch': arch}]),
        # masques : zone inondée (interdite) et zone boueuse (vitesse limitée)
        node('nav2_map_server', 'map_server', 'keepout_mask_server', [
            {'yaml_filename': mapfile('keepout_mask.yaml'), 'topic_name': '/keepout_mask'}]),
        node('nav2_map_server', 'costmap_filter_info_server', 'keepout_info_server', [
            {'type': 0, 'filter_info_topic': '/keepout_filter_info', 'mask_topic': '/keepout_mask',
             'base': 0.0, 'multiplier': 1.0}]),
        node('nav2_map_server', 'map_server', 'speed_mask_server', [
            {'yaml_filename': mapfile('speed_mask.yaml'), 'topic_name': '/speed_mask'}]),
        node('nav2_map_server', 'costmap_filter_info_server', 'speed_info_server', [
            {'type': 1, 'filter_info_topic': '/speed_filter_info', 'mask_topic': '/speed_mask',
             'base': 0.0, 'multiplier': 1.0}]),
        manager('lifecycle_manager_filters', ['keepout_mask_server', 'keepout_info_server',
                                              'speed_mask_server', 'speed_info_server']),
    ]
    if arch == 'A':
        prior = get('map') or mapfile('carte_avant.yaml')
        actions += [
            node('nav2_map_server', 'map_server', 'map_server', [{'yaml_filename': prior}]),
            node('nav2_amcl', 'amcl', 'amcl', [nav_file]),
            manager('lifecycle_manager_localization', ['map_server', 'amcl']),
        ]
    else:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={'slam_params_file': cfg('slam.yaml'), 'use_sim_time': 'true'}.items()))

    actions += [
        node('nav2_controller', 'controller_server', parameters=[nav_file], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        node('nav2_planner', 'planner_server', 'planner_server', [nav_file]),
        node('nav2_behaviors', 'behavior_server', 'behavior_server', [nav_file], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        node('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', [nav_file]),
        node('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother', [nav_file],
             remappings=[('cmd_vel', 'cmd_vel_nav')]),
        node('nav2_collision_monitor', 'collision_monitor', 'collision_monitor', [nav_file]),
        manager('lifecycle_manager_navigation', ['controller_server', 'planner_server', 'behavior_server',
                                                 'velocity_smoother', 'collision_monitor', 'bt_navigator']),
    ]
    if gui:
        actions.append(ExecuteProcess(cmd=['gz', 'sim', '-g', '-v', '1'], output='screen'))
    if get('rviz') == 'true':
        actions.append(node('rviz2', 'rviz2', arguments=['-d', os.path.join(share, 'rviz', 'cyclone.rviz')]))
    if get('mission') == 'true':
        mission = node('cyclone_robot', 'mission.py', 'mission', [
            {'arch': arch, 'output': get('output'), 'case': get('case'), 'route': get('route'),
             'relocalisation': get('relocalisation') == 'true'}],
            on_exit=[] if get('stay') == 'true' else _shutdown())
        if gui:      # la mission part quand la fenêtre Gazebo est prête
            waiter = wait_for_gui()
            actions += [waiter, RegisterEventHandler(OnProcessExit(target_action=waiter, on_exit=[mission]))]
        else:
            actions.append(mission)
    return actions


def _shutdown():
    from launch.actions import EmitEvent
    from launch.events import Shutdown
    return [EmitEvent(event=Shutdown(reason='mission terminée'))]


def generate_launch_description():
    defaults = {'arch': 'A', 'world': 'apres', 'x': '0.0', 'y': '0.0', 'yaw': '0.0', 'map': '',
                'gui': 'false', 'rviz': 'false', 'mission': 'true', 'output': '/tmp/mission.json',
                'case': 'nominal', 'route': 'pois', 'stay': 'false',
                'filtre_lidar': 'false', 'relocalisation': 'false', 'rendu_capteurs': 'cpu'}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=setup)])
