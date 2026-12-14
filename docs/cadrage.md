# Cadrage (livrable J+2) : robot d'inspection après un cyclone

## Mission
Depuis sa base, un robot terrestre inspecte 5 points d'un quartier de Toamasina dévasté (école, maison
signalée n°1, pont, CSB, maison n°2), puis revient. La maison n°2 est en zone inondée : elle doit être
abandonnée proprement. Question étudiée : faut-il se fier à la carte d'avant le cyclone (A) ou
cartographier en direct (B) ?

## Robot, capteurs, actionneurs
TurtleBot3 Waffle simulé, différentiel. LiDAR 2D 360° (3,5 m), encodeurs de roues, IMU ; deux moteurs.
v = r(ωR + ωL)/2, ω = r(ωR − ωL)/L, avec r = 0,033 m et L = 0,287 m. Non holonome, 0,26 m/s maximum.

## Architecture
LiDAR → EKF (odométrie + IMU) → AMCL (A) ou slam_toolbox (B) → A* (Smac Planner 2D) → Regulated Pure Pursuit →
lissage → Collision Monitor → moteurs. Superviseur de sûreté, Keepout Zone, Speed Filter, rosbag2.

## Critères de réussite et métriques
Points accessibles atteints à moins de 0,5 m, aucune collision, jamais dans la zone inondée, retour à la base,
arrêt propre en cas de danger ou de panne. Métriques : taux de succès, temps, longueur, distance minimale
aux obstacles, RMSE de localisation, qualité de la carte (B). 10 essais pour B (architecture retenue), 5 pour A (référence) et
4 cas limites.

## Rôles (à attribuer)
| Rôle | Fichiers principaux | Membre |
| --- | --- | --- |
| 1. Système / cinématique | `cyclone_robot/kinematics/`, `cyclone_robot/common/`, fiche mission | |
| 2. Perception / localisation | `config/ekf.yaml`, `amcl.yaml`, `slam.yaml` | |
| 3. Planification / commande | `config/nav2.yaml` | |
| 4. Simulation / intégration | `cyclone_robot/world/`, `launch/`, Git | |
| 5. Expérimentation / sûreté | `cyclone_robot/experiments/`, `cyclone_robot/mission/`, `cyclone_robot/safety/` | |
