# Robot d'inspection après un cyclone : carte d'avant ou SLAM en direct ?
> Mini-projet de robotique mobile · Master 2 SDIA · Université de Fianarantsoa · cours du Dr Iadaloharivola Randria
> Groupe : [membre 1], [membre 2], [membre 3], [membre 4], [membre 5] · Code : github.com/hunter609/cyclone-inspection-bot

## 1. Mission et état de l'art ciblé
En février 2026, les cyclones Fytia puis Gezani ont touché plus de 681 000 personnes à Madagascar, et l'état de catastrophe nationale a été déclaré le 12 février (OMS, Health Cluster). Après un cyclone, débris, arbres couchés, murs effondrés et zones inondées rendent la carte d'avant périmée, et envoyer des secouristes à pied est dangereux. Les moyens aériens existent (formation drones du PAM en 2018, cartographie de crise de MapAction depuis 2012), mais un drone ne vérifie pas l'accès au sol : entrée d'un bâtiment, passage sous les arbres, praticabilité réelle d'une rue.

**Mission.** Un robot terrestre part de sa base dans un quartier sinistré de Toamasina, inspecte cinq points d'intérêt (école, maison signalée n°1, pont, centre de santé de base CSB, maison signalée n°2), produit une carte à jour et revient à la base. La maison n°2 est placée dans la zone inondée : elle doit être abandonnée proprement (cas limite volontaire).

**Critères de réussite.** Atteindre chaque point accessible à moins de 0,5 m ; aucune collision ; ne jamais entrer dans la zone inondée ; revenir à la base ; s'arrêter proprement en cas de danger ou de panne de capteur.

**Question étudiée.** Faut-il se fier à la carte d'avant le cyclone (architecture A : localisation AMCL, filtre particulaire de Monte-Carlo, sur la carte périmée) ou cartographier en direct (architecture B : SLAM, localisation et cartographie simultanées, avec slam_toolbox) ? AMCL est la référence de localisation sur carte connue ; le SLAM par graphe de poses (Durrant-Whyte et Bailey, 2006) s'est imposé quand l'environnement est inconnu ou modifié. Tout le reste est identique entre A et B, ce qui rend la comparaison honnête.

## 2. Plateforme, modèle et architecture
**Plateforme.** TurtleBot3 Waffle simulé dans Gazebo Harmonic : robot différentiel à deux roues motrices commandées séparément. Capteurs : LiDAR 2D 360° (portée 3,5 m, 360 mesures à 10 Hz, bruit gaussien de 1 cm), encodeurs de roues, IMU. Actionneurs : deux moteurs de roues.

**Modèle cinématique.** Avec r = 0,033 m le rayon des roues et L = 0,287 m l'entraxe :
v = r (ωR + ωL) / 2 et ω = r (ωR − ωL) / L, puis ẋ = v cos θ, ẏ = v sin θ, θ̇ = ω.
Le robot est non holonome (pas de déplacement latéral) et tourne sur place quand ωR = −ωL. Ces équations sont implémentées et testées (`cyclone_robot/geometry.py`, intégration exacte sur un arc : un tour complet ramène au point de départ).

**Limites de mobilité.** Vitesse maximale 0,26 m/s, aucune traversée d'eau, de marches ni de gros débris. Elles justifient la zone interdite (inondation, *Keepout Zone* de Nav2) et la vitesse réduite à 50 % dans la boue (*Speed Filter*). Eau et boue sont signalées au robot par des masques, comme le ferait une équipe de secours qui balise une zone ; elles ne sont pas simulées physiquement.

**Architecture (ROS 2 Jazzy, Nav2).** Boucle percevoir → se localiser → planifier → commander → surveiller : LiDAR, encodeurs et IMU ; filtre de Kalman étendu (EKF, robot_localization) qui fusionne odométrie et IMU ; localisation A ou B ; planificateur global A* (Smac Planner 2D) ; contrôleur local *Regulated Pure Pursuit* ; lissage des vitesses ; *Collision Monitor* ; moteurs. Un superviseur de sûreté surveille le LiDAR et l'incertitude de localisation. Une seule commande lance l'ensemble : `ros2 launch cyclone_robot bringup.launch.py arch:=B`.

**Monde.** Le quartier (11,4 m × 9,4 m, 7 bâtiments, 7 repères fixes) existe en deux versions générées depuis un même fichier `scenario.yaml` : « avant » et « après » le cyclone. Après : route effondrée qui coupe la rue centrale, mur effondré, arbre couché, trois zones de débris, zone inondée et zone boueuse. Un test automatique vérifie que chaque passage est soit fermé (< 0,4 m), soit franchissable avec marge (> 0,8 m).

![Figure 1 : le quartier après le cyclone (gris : bâtiments, brun : dégâts, bleu : zone inondée, beige : boue).](../results/scene_apres.png){11}

## 3. Perception et localisation
**Odométrie et fusion.** L'EKF fusionne les vitesses des roues et la vitesse de rotation de l'IMU ; il est initialisé à la pose de départ connue (base), ce qui aligne le repère de la carte sur celui du quartier pour A comme pour B.

**Architecture A.** La carte d'avant a été construite une fois par SLAM dans le monde « avant », en suivant un parcours de 25 points (script `run_trials.py map`). AMCL (500 à 2000 particules, modèle de vraisemblance) localise ensuite le robot sur cette carte dans le monde « après ». Les dégâts, absents de la carte, sont des mesures aberrantes pour AMCL mais sont ajoutés à la carte de coûts par la couche d'obstacles.

**Architecture B.** slam_toolbox (mode asynchrone, résolution 5 cm) construit la carte pendant la mission. Le quartier étant répétitif, les fermetures de boucle ne sont acceptées que proches et très ressemblantes ; sept repères dissymétriques (piliers, auvents) évitent les fausses associations qui, lors des premiers essais, avaient décalé la carte de plusieurs mètres.

**Mesure de localisation.** Erreur de position entre la pose estimée (transformation map → base_footprint) et la vraie pose donnée par Gazebo, échantillonnée à 5 Hz, résumée par sa RMSE. La qualité de la carte de B est comparée à la carte vraie du monde « après » : exactitude des cases connues, précision des cases occupées et couverture.

## 4. Planification et commande
**Planification globale.** A* sur la grille de coûts (Smac Planner 2D, 8-connexité, f(n) = g(n) + h(n)). Le coût de déplacement pénalise la proximité des obstacles (gonflement de 0,6 m), ce qui centre le chemin dans les rues. NavFn, essayé d'abord, échouait parfois en mode A* (« potentiel légal mais aucun chemin ») : nous l'avons remplacé. La replanification a lieu à chaque cycle de l'arbre de comportement : quand le LiDAR découvre un débris, le chemin est recalculé.

**Suivi de trajectoire.** *Regulated Pure Pursuit* : le robot vise un point à 0,35 m devant lui sur le chemin, tourne d'abord sur place si l'écart d'orientation dépasse 0,5 rad, et ralentit près des obstacles et à l'approche du but. Comportements de secours : recul, rotation, attente.

**Zones.** La zone inondée est un masque *Keepout* dans les deux cartes de coûts : le planificateur ne trouve aucun chemin vers la maison n°2, qui est déclarée inaccessible et abandonnée. La zone boueuse est un masque *Speed Filter* qui limite la vitesse à 50 %.

**Comparaison.** La comparaison porte sur deux architectures complètes de localisation et cartographie (A et B), avec planificateur, contrôleur, paramètres et sûreté identiques.

## 5. Protocole, résultats et incidents
<!-- RESULTATS -->

## 6. Sûreté, limites et contributions
**Sûreté.** (1) *Collision Monitor* : arrêt si au moins 4 points LiDAR entrent dans une zone de 0,30 m devant le robot, orientée selon le sens du mouvement. (2) Perte de capteur : sans donnée LiDAR pendant plus de 1 s, le *Collision Monitor* et le superviseur imposent une vitesse nulle. (3) Perte de localisation : si la variance de position dépasse 1 m², la mission s'arrête puis le robot tente un retour à la base. (4) Journalisation et rejeu : chaque essai est enregistré avec rosbag2 (format MCAP) et rejouable avec `ros2 bag play`.

**Limites.** Résultats en simulation seulement ; boue et eau signalées par masques ; un seul quartier ; rendu sans carte graphique sous WSL (simulation à environ 0,6 fois le temps réel, sans effet sur les mesures exprimées en temps simulé) ; en B, la perte de localisation est injectée sur la covariance publiée, elle teste donc la chaîne de sûreté et non un vrai décrochage du SLAM ; A repose sur 5 essais seulement.

**Contributions.**

| Rôle | Membre | Contribution (fichiers, commits) |
| --- | --- | --- |
| 1. Système, cinématique | [nom] | modèle, limites, fiche mission (`geometry.py`) |
| 2. Perception, localisation | [nom] | EKF, AMCL, slam_toolbox, carte d'avant, RMSE |
| 3. Planification, commande | [nom] | Nav2, A*, Pure Pursuit, Keepout, Speed Filter |
| 4. Simulation, intégration | [nom] | mondes, lancement, dépôt Git |
| 5. Expérimentation, sûreté | [nom] | essais, cas limites, rosbag, analyse |

**Références.** Pruski A., *Robotique mobile : la planification de trajectoire*, Hermès, 1996 · Randria I., *De la planification de trajectoires à l'aide à la décision*, thèse, 2008 · LaValle S., *Planning Algorithms*, Cambridge University Press, 2006 · Durrant-Whyte H., Bailey T., « Simultaneous Localization and Mapping », IEEE Robotics & Automation Magazine, 2006 · Macenski S. et al., documentation Nav2 et slam_toolbox · OMS Health Cluster Madagascar, 2026.
