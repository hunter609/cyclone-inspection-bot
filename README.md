# Robot d'inspection après un cyclone

Un TurtleBot3 Waffle simulé inspecte un quartier sinistré. On compare **A** (AMCL sur la carte d'avant le
cyclone) et **B** (SLAM en direct avec slam_toolbox). Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic.

## Installation
```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-ros-gz \
  ros-jazzy-turtlebot3-gazebo ros-jazzy-robot-localization ros-jazzy-rosbag2-storage-mcap
mkdir -p ~/robot_cyclone_ws/src && cd ~/robot_cyclone_ws/src   # placer le dépôt ici sous le nom cyclone_robot
cd ~/robot_cyclone_ws && colcon build --symlink-install && source install/setup.bash
```

## Commande de lancement
```bash
ros2 launch cyclone_robot bringup.launch.py arch:=A rviz:=true gui:=true   # ou arch:=B
```
Arguments : `arch` (A/B), `world` (apres/avant), `x y yaw` (départ), `gui`, `rviz`, `mission`,
`case` (nominal, debris, pluie, coupure, localisation), `output` (rapport JSON).
Sous WSL, si l'affichage de Gazebo est incorrect : `export LIBGL_ALWAYS_SOFTWARE=1`.

## Reproduire les résultats
```bash
cd ~/robot_cyclone_ws/src/cyclone_robot
python3 scripts/generate_assets.py     # mondes, masques, carte vraie, modèle (depuis config/scenario.yaml)
python3 scripts/run_trials.py map      # carte d'avant le cyclone (SLAM dans le monde « avant »)
python3 scripts/run_trials.py trials   # 10 essais A et 10 essais B, avec rosbag
python3 scripts/run_trials.py cases    # cas limites
python3 scripts/analyze.py             # CSV et graphiques dans results/
```
Rejeu d'un essai : `ros2 bag play results/bags/essai_A_00 --clock`.
Tests unitaires : `colcon test --packages-select cyclone_robot && colcon test-result --verbose`.

## Arborescence
| Dossier | Contenu |
| --- | --- |
| `config/` | scénario, Nav2, AMCL, slam_toolbox, EKF, pont Gazebo |
| `launch/` | commande unique |
| `scripts/` | mission, sûreté, injection de pannes, essais, analyse, génération |
| `cyclone_robot/` | modèle cinématique et métriques |
| `worlds/`, `maps/`, `models/` | fichiers générés |
| `results/` | CSV, graphiques, rapports JSON (les bags ne sont pas versionnés : trop lourds) |
| `docs/` | cadrage |
