# Voir et tester le robot à la main

Tout se fait dans le terminal **Ubuntu** (WSL). Chaque nouveau terminal doit d'abord charger le projet :
```bash
cd ~/robot_cyclone_ws && source install/setup.bash
```
Ne lance qu'une simulation à la fois. Sous WSL, le rendu se fait sans carte graphique : compte environ
une minute avant que le robot soit prêt, et une simulation un peu plus lente que le temps réel.
Si Gazebo s'affiche mal : `export LIBGL_ALWAYS_SOFTWARE=1` avant de lancer.

## 1. Regarder la mission automatique
```bash
ros2 launch cyclone_robot bringup.launch.py arch:=B gui:=true rviz:=true stay:=true
```
- **Gazebo** montre le quartier en 3D ; **RViz** montre ce que le robot perçoit : carte, LiDAR, chemin prévu.
- Le robot part seul vers l'école, la maison 1, le pont et le CSB, abandonne la maison 2 (zone inondée), puis rentre.
- Remplace `arch:=B` par `arch:=A` pour l'architecture avec la carte d'avant.
- `Ctrl+C` ferme tout. Des messages `process has died` à la fermeture sont normaux.

## 2. Donner soi-même les destinations
```bash
ros2 launch cyclone_robot bringup.launch.py arch:=B gui:=true rviz:=true mission:=false
```
Dans RViz, après environ une minute :
1. Clique sur **Nav2 Goal** dans la barre du haut.
2. Clique sur la carte à l'endroit voulu et, sans relâcher, tire pour choisir l'orientation.
3. Le robot calcule un chemin (ligne) et s'y rend en évitant les obstacles.

Essaie un point dans la zone inondée (en bas à gauche, autour de x = 2, y = −3,7) : le robot refuse, aucun
chemin n'est autorisé. En A, si la position du robot paraît fausse dans RViz, utilise **2D Pose Estimate**
pour la corriger.

## 3. Piloter au clavier, sous la protection de la sûreté
Avec la simulation du point 2 ouverte, dans un **deuxième terminal** :
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=cmd_vel_nav
```
Touches : `i` avancer, `,` reculer, `j` et `l` tourner, `k` s'arrêter. Les commandes passent par le lissage
et le Collision Monitor : fonce vers un mur, le robot s'arrête de lui-même à environ 30 cm.

## 4. Provoquer les pannes et les cas limites
Toujours avec une simulation ouverte, dans un autre terminal :
```bash
ros2 topic pub --once /fault std_msgs/msg/String "{data: rain}"    # LiDAR sous la pluie (voir les points dans RViz)
ros2 topic pub --once /fault std_msgs/msg/String "{data: cut}"     # coupure du LiDAR : arrêt en environ 1 s
ros2 topic pub --once /fault std_msgs/msg/String "{data: clear}"   # retour à la normale
ros2 topic echo /safety_state                                      # état de sûreté (OK, SENSOR_LOSS...)
```
Faire tomber un débris (ici devant l'école) :
```bash
ros2 run ros_gz_sim create -world quartier -x 1.2 -y 3.4 -z 0.2 -string '<sdf version="1.8"><model name="debris"><static>true</static><link name="l"><collision name="c"><geometry><box><size>0.3 0.3 0.4</size></box></geometry></collision><visual name="v"><geometry><box><size>0.3 0.3 0.4</size></box></geometry></visual></link></model></sdf>'
```
Les cas limites automatiques se lancent aussi directement, par exemple :
`ros2 launch cyclone_robot bringup.launch.py arch:=B gui:=true rviz:=true stay:=true case:=pluie`
(valeurs : `debris`, `pluie`, `coupure`, `localisation`). Options d'amélioration : `filtre_lidar:=true`
(filtre médian du LiDAR) et `relocalisation:=true` (relocalisation globale après une perte).

## 5. Rejouer un essai enregistré
Sans simulation, à partir d'un rosbag :
```bash
cd ~/robot_cyclone_ws/src/cyclone_robot
ros2 run rviz2 rviz2 -d rviz/cyclone.rviz --ros-args -p use_sim_time:=true &
ros2 bag play results/bags/essai_B_00 --clock
```

## 6. Vérifier que tout est correct
```bash
cd ~/robot_cyclone_ws && colcon build --symlink-install && colcon test --packages-select cyclone_robot
colcon test-result --verbose          # doit afficher 0 errors, 0 failures
cd src/cyclone_robot && python3 scripts/run_trials.py one --arch B   # un essai mesuré complet
```
Le rapport de l'essai s'affiche à la fin (succès, temps, longueur, RMSE, collisions).
