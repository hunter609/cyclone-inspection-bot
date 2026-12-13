# Robot d'inspection après un cyclone

Un TurtleBot3 Waffle simulé inspecte un quartier sinistré. On compare **A** (AMCL sur la carte d'avant le
cyclone) et **B** (SLAM en direct avec slam_toolbox). Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic.

## Installation
```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-ros-gz \
  ros-jazzy-turtlebot3-gazebo ros-jazzy-robot-localization ros-jazzy-rosbag2-storage-mcap \
  ros-jazzy-nav2-smac-planner
mkdir -p ~/robot_cyclone_ws/src && cd ~/robot_cyclone_ws/src
git clone https://github.com/hunter609/cyclone-inspection-bot.git cyclone_robot
cd ~/robot_cyclone_ws && colcon build --symlink-install && source install/setup.bash
```

## Commande de lancement
```bash
ros2 launch cyclone_robot bringup.launch.py arch:=B gui:=true rviz:=true stay:=true   # ou arch:=A
```
Le robot démarre seul après environ une minute, fait la mission puis s'arrête ; `Ctrl+C` ferme tout.
Arguments : `arch` (A/B), `world` (apres/avant), `x y yaw` (départ), `gui`, `rviz`, `mission`,
`case` (nominal, debris, pluie, coupure, localisation), `output` (rapport JSON).
Sous WSL, si l'affichage de Gazebo est incorrect : `export LIBGL_ALWAYS_SOFTWARE=1`.

## Reproduire les résultats
```bash
cd ~/robot_cyclone_ws/src/cyclone_robot
python3 scripts/generate_assets.py     # mondes, masques, carte vraie, modèle (depuis config/scenario.yaml)
python3 scripts/run_trials.py map      # carte d'avant le cyclone (SLAM dans le monde « avant »)
python3 scripts/run_trials.py trials --arch B        # 10 essais B, avec rosbag
python3 scripts/run_trials.py trials --arch A -n 5   # 5 essais A (référence)
python3 scripts/run_trials.py cases    # 4 cas limites x 2 architectures
python3 scripts/analyze.py             # CSV et graphiques dans results/
python3 scripts/make_video.py          # vidéo de démonstration results/demo.mp4
python3 scripts/build_report.py        # docs/rapport.md -> docs/rapport.docx
```
Rejeu d'un essai : `ros2 bag play results/bags/essai_A_00 --clock`.
Tests unitaires : `colcon test --packages-select cyclone_robot && colcon test-result --verbose`.

## Résultats
Monde « après », 10 essais B et 5 essais A (moyenne ± écart-type), détail dans `results/` :

| Mesure | A · AMCL, carte d'avant | B · SLAM |
| --- | --- | --- |
| Missions complètes | 5 / 5 | 10 / 10 |
| Temps (s) | 133,8 ± 0,4 | 130,7 ± 0,4 |
| Longueur (m) | 29,18 ± 0,09 | 29,19 ± 0,09 |
| Dégagement minimal (m) | 0,34 ± 0,01 | 0,36 ± 0,01 |
| RMSE de localisation (m) | 0,103 ± 0,005 | 0,070 ± 0,013 |

Cas limites : débris contourné par A et B ; sous la pluie, A finit la mission, B atteint 2 points sur 4 ;
coupure du LiDAR, arrêt en 1 s pour les deux ; perte de localisation, seul B rentre à la base. Aucune collision.
Améliorations en option (`filtre_lidar:=true`, `relocalisation:=true`, campagne `run_trials.py improve`) :
sous la pluie, B filtré réussit 4 points sur 4 ; avec la relocalisation globale, A rentre après une perte de localisation.
Guide de test manuel : `docs/test_manuel.md`. Les rosbags (environ 30 Mo par essai) ne sont pas versionnés.

## Arborescence
| Dossier | Contenu |
| --- | --- |
| `config/` | scénario, Nav2, AMCL, slam_toolbox, EKF, pont Gazebo |
| `launch/` | commande unique |
| `scripts/` | mission, sûreté, injection de pannes, essais, analyse, génération |
| `cyclone_robot/` | modèle cinématique et métriques |
| `worlds/`, `maps/`, `models/` | fichiers générés |
| `results/` | CSV, graphiques, rapports JSON (les bags ne sont pas versionnés : trop lourds) |
| `docs/` | cadrage, rapport (Markdown et Word), texte de la démo |

## Choix techniques
| Brique | Choix | Raison |
| --- | --- | --- |
| Fusion | EKF (robot_localization), odométrie + IMU | estimation lissée, initialisée à la base |
| Localisation A | AMCL sur la carte d'avant | référence sur carte connue |
| Localisation B | slam_toolbox (asynchrone) | carte à jour des dégâts |
| Planification | A* (Smac Planner 2D) | optimal, plus fiable que NavFn en mode A* |
| Suivi | Regulated Pure Pursuit | simple, ralentit près des obstacles |
| Sûreté | Collision Monitor + superviseur | arrêt à 0,30 m, perte LiDAR > 1 s, localisation incertaine |

## Problèmes rencontrés et corrections
- Fausses fermetures de boucle du SLAM dans un quartier répétitif : repères dissymétriques et critères de boucle plus stricts.
- `map_start_pose` ignoré par slam_toolbox : l'EKF est initialisé à la pose de départ.
- Nav2 Jazzy rejette par défaut les points d'obstacle au-dessus de 0 m : `max_obstacle_height` explicite (test dédié).
- NavFn en mode A* échouait parfois (« legal potential ») : remplacement par Smac Planner 2D.
- Passages de largeur ambiguë bloquant le robot : test qui impose < 0,4 m ou > 0,8 m.
