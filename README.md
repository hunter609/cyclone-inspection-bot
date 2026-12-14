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
Avec `gui:=true`, la fenêtre Gazebo met 20 s à 2 min à charger le quartier. RViz affiche tout de
suite le robot, le LiDAR et la carte, mais **la mission n'est lancée qu'une fois la fenêtre Gazebo
prête** (message `[cyclone] fenêtre Gazebo prête : départ de la mission`) : le robot reste à la base
jusque-là, et les deux fenêtres montrent la même chose.

Sous WSL2, le serveur Gazebo (capteurs, sans fenêtre) est rendu **sur le CPU** même si
`GALLIUM_DRIVER=d3d12` est défini : avec le pilote GPU d3d12, le LiDAR doit relire chaque balayage
du GPU vers le CPU à travers la virtualisation, et la simulation tombait à 0,03 × le temps réel
(0,6 × sur le CPU, mesuré sur Intel Iris Xe). RViz et l'interface Gazebo (`gui:=true`) gardent le
GPU pour l'affichage. Argument `rendu_capteurs:=cpu|gpu|herite` (par défaut `cpu` ; `herite`
sur une machine Linux avec un vrai GPU). Le LiDAR ignore aussi le décor (masque de visibilité) :
il ne rend que les obstacles. Si l'affichage d'une fenêtre est incorrect : `export LIBGL_ALWAYS_SOFTWARE=1`.

## Reproduire les résultats
```bash
cd ~/robot_cyclone_ws/src/cyclone_robot
python3 scripts/generate_assets.py     # mondes, masques, carte vraie, modèle (depuis config/scenario.yaml)
python3 scripts/run_trials.py map      # carte d'avant le cyclone (SLAM dans le monde « avant »)
python3 scripts/run_trials.py trials  # 10 essais A + 10 essais B, alternés, avec rosbag
python3 scripts/run_trials.py cases    # 4 cas limites x 2 architectures
python3 scripts/analyze.py             # CSV et graphiques dans results/
```
Rejeu d'un essai : `ros2 bag play results/bags/essai_A_00 --clock`.
Tests unitaires : `colcon test --packages-select cyclone_robot && colcon test-result --verbose`
(ou directement `python3 -m pytest test`).

## Résultats
Monde « après », 10 essais A et 10 essais B (moyenne ± écart-type), détail dans `results/` :

| Mesure | A · AMCL, carte d'avant | B · SLAM |
| --- | --- | --- |
| Missions complètes | 10 / 10 | 10 / 10 |
| Temps (s) | 133,7 ± 0,7 | 130,7 ± 0,4 |
| Longueur (m) | 29,13 ± 0,12 | 29,19 ± 0,09 |
| Dégagement minimal (m) | 0,34 ± 0,01 | 0,36 ± 0,01 |
| RMSE de localisation (m) | 0,104 ± 0,004 | 0,070 ± 0,013 |

Cas limites : débris contourné par A et B ; sous la pluie, A finit la mission, B atteint 2 points sur 4 ;
coupure du LiDAR, arrêt en 1 s pour les deux ; perte de localisation, seul B rentre à la base. Aucune collision.
Améliorations en option (`filtre_lidar:=true`, `relocalisation:=true`, campagne `run_trials.py improve`) :
sous la pluie, B filtré réussit 4 points sur 4 ; avec la relocalisation globale, A rentre après une perte de localisation.
Guide de test manuel : `docs/test_manuel.md`. Les rosbags (environ 30 Mo par essai) ne sont pas versionnés.

## Arborescence
Le code Python est rangé par fonctionnalité dans le paquet `cyclone_robot/` ; `scripts/` ne contient
que les points d'entrée (mêmes noms qu'avant, appelés par le lancement et les commandes ci-dessus).

| Dossier | Contenu |
| --- | --- |
| `cyclone_robot/common/` | chemins, lecture du scénario, dimensions du robot, géométrie, cartes |
| `cyclone_robot/kinematics/` | modèle cinématique du robot différentiel |
| `cyclone_robot/mission/` | nœud de mission (`node.py`), mesures (`metrics.py`), cas limites (`faults.py`) |
| `cyclone_robot/safety/` | superviseur de sûreté, relais LiDAR, filtre anti-pluie |
| `cyclone_robot/experiments/` | lancement des essais (`runner.py`, `plans.py`), analyse et figures |
| `cyclone_robot/world/` | génération des mondes, masques Nav2, modèle du robot |
| `cyclone_robot/world/decor/` | décor réaliste : sol peint, maisons, toits, dégâts, cailloux, alentours |
| `scripts/` | points d'entrée : `mission.py`, `safety_supervisor.py`, `scan_injector.py`, `run_trials.py`, `analyze.py`, `generate_assets.py` |
| `config/` | scénario, Nav2, AMCL, slam_toolbox, EKF, pont Gazebo |
| `launch/` | commande unique |
| `worlds/`, `maps/`, `models/` | fichiers générés (textures et toits dans `models/quartier/`) |
| `test/` | tests par fonctionnalité, dont la règle du décor sur les mondes générés |
| `results/` | CSV, graphiques, rapports JSON (les bags ne sont pas versionnés : trop lourds) |
| `docs/` | cadrage, rapport (Markdown et Word), texte de la démo |

## Monde réaliste
Le quartier « après » montre des maisons enduites aux toits de tôle (deux arrachés), des fenêtres brisées
et volets arrachés, des fissures et nids-de-poule (certains remplis d'eau), de la boue avec ornières, une zone
inondée d'eau trouble, des gravats, cailloux, branches et feuilles, un arbre couché, et des cocotiers hors de
l'enceinte. Le décor **ne change rien à ce que mesure le LiDAR** : au sol, tout reste sous 8 cm (le LiDAR balaie
à 13 cm), les trous et flaques sont peints dans la texture du sol, et chaque obstacle garde exactement sa boîte de
collision. Les cartes et les essais déjà enregistrés restent donc valables ; `test/test_world_decor.py` le vérifie.
Positions des nids-de-poule et toits arrachés : section `decor` de `config/scenario.yaml`.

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
