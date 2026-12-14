# Robot d'inspection après un cyclone : carte d'avant ou SLAM en direct ?

## 1. Mission et état de l'art ciblé
En février 2026, les cyclones Fytia puis Gezani ont touché plus de 681 000 personnes à Madagascar, et l'état de catastrophe nationale a été déclaré le 12 février (OMS, Health Cluster). Après un cyclone, débris, arbres couchés, murs effondrés et zones inondées rendent la carte d'avant périmée, et envoyer des secouristes à pied est dangereux. Les moyens aériens existent (formation drones du PAM en 2018, cartographie de crise de MapAction depuis 2012), mais un drone ne vérifie pas l'accès au sol : entrée d'un bâtiment, passage sous les arbres, praticabilité réelle d'une rue.

**Mission.** Un robot terrestre part de sa base dans un quartier sinistré de Toamasina, inspecte cinq points d'intérêt (école, maison signalée n°1, pont, centre de santé de base CSB, maison signalée n°2), produit une carte à jour et revient à la base. La maison n°2 est placée dans la zone inondée : elle doit être abandonnée proprement (cas limite volontaire).

**Critères de réussite.** Atteindre chaque point accessible à moins de 0,5 m ; aucune collision ; ne jamais entrer dans la zone inondée ; revenir à la base ; s'arrêter proprement en cas de danger ou de panne de capteur.

**Question étudiée.** Faut-il se fier à la carte d'avant le cyclone (architecture A : localisation AMCL, filtre particulaire de Monte-Carlo, sur la carte périmée) ou cartographier en direct (architecture B : SLAM, localisation et cartographie simultanées, avec slam_toolbox) ? AMCL est la référence de localisation sur carte connue ; le SLAM par graphe de poses (Durrant-Whyte et Bailey, 2006) s'est imposé quand l'environnement est inconnu ou modifié. Tout le reste est identique entre A et B, ce qui rend la comparaison honnête.

## 2. Plateforme, modèle et architecture
**Plateforme.** TurtleBot3 Waffle simulé dans Gazebo Harmonic : robot différentiel à deux roues motrices commandées séparément. Capteurs : LiDAR 2D 360° (portée 3,5 m, 360 mesures à 10 Hz, bruit gaussien de 1 cm), encodeurs de roues, IMU. Actionneurs : deux moteurs de roues.

**Modèle cinématique.** Avec r = 0,033 m le rayon des roues et L = 0,287 m l'entraxe :
v = r (ωR + ωL) / 2 et ω = r (ωR − ωL) / L, puis ẋ = v cos θ, ẏ = v sin θ, θ̇ = ω.
Le robot est non holonome (pas de déplacement latéral) et tourne sur place quand ωR = −ωL. Ces équations sont implémentées et testées (`cyclone_robot/kinematics/model.py`, intégration exacte sur un arc : un tour complet ramène au point de départ).

**Limites de mobilité.** Vitesse maximale 0,26 m/s, aucune traversée d'eau, de marches ni de gros débris. Elles justifient la zone interdite (inondation, *Keepout Zone* de Nav2) et la vitesse réduite à 50 % dans la boue (*Speed Filter*). Eau et boue sont signalées au robot par des masques, comme le ferait une équipe de secours qui balise une zone ; elles ne sont pas simulées physiquement.

**Architecture (ROS 2 Jazzy, Nav2).** Boucle percevoir → se localiser → planifier → commander → surveiller : LiDAR, encodeurs et IMU ; filtre de Kalman étendu (EKF, robot_localization) qui fusionne odométrie et IMU ; localisation A ou B ; planificateur global A\* (Smac Planner 2D) ; contrôleur local *Regulated Pure Pursuit* ; lissage des vitesses ; *Collision Monitor* ; moteurs. Un superviseur de sûreté surveille le LiDAR et l'incertitude de localisation. Une seule commande lance l'ensemble : `ros2 launch cyclone_robot bringup.launch.py arch:=B`.

**Monde.** Le quartier (11,4 m × 9,4 m, 7 bâtiments, 7 repères fixes) existe en deux versions générées depuis un même fichier `scenario.yaml` : « avant » et « après » le cyclone. Après : route effondrée qui coupe la rue centrale, mur effondré, arbre couché, trois zones de débris, zone inondée et zone boueuse. Un test automatique vérifie que chaque passage est soit fermé (< 0,4 m), soit franchissable avec marge (> 0,8 m).

![Figure 1 : le quartier après le cyclone (gris : bâtiments, brun : dégâts, bleu : zone inondée, beige : boue).](../results/scene_apres.png){11}

## 3. Perception et localisation
**Odométrie et fusion.** L'EKF fusionne les vitesses des roues et la vitesse de rotation de l'IMU ; il est initialisé à la pose de départ connue (base), ce qui aligne le repère de la carte sur celui du quartier pour A comme pour B.

**Architecture A.** La carte d'avant a été construite une fois par SLAM dans le monde « avant », en suivant un parcours de 25 points (script `run_trials.py map`). AMCL (500 à 2000 particules, modèle de vraisemblance) localise ensuite le robot sur cette carte dans le monde « après ». Les dégâts, absents de la carte, sont des mesures aberrantes pour AMCL mais sont ajoutés à la carte de coûts par la couche d'obstacles.

**Architecture B.** slam_toolbox (mode asynchrone, résolution 5 cm) construit la carte pendant la mission. Le quartier étant répétitif, les fermetures de boucle ne sont acceptées que proches et très ressemblantes ; sept repères dissymétriques (piliers, auvents) évitent les fausses associations qui, lors des premiers essais, avaient décalé la carte de plusieurs mètres.

**Mesure de localisation.** Erreur de position entre la pose estimée (transformation map → base_footprint) et la vraie pose donnée par Gazebo, échantillonnée à 5 Hz, résumée par sa RMSE. La qualité de la carte de B est comparée à la carte vraie du monde « après » : exactitude des cases connues, précision des cases occupées et couverture.

## 4. Planification et commande
**Planification globale.** A\* sur la grille de coûts (Smac Planner 2D, 8-connexité, f(n) = g(n) + h(n)). Le coût de déplacement pénalise la proximité des obstacles (gonflement de 0,6 m), ce qui centre le chemin dans les rues. NavFn, essayé d'abord, échouait parfois en mode A\* (« potentiel légal mais aucun chemin ») : nous l'avons remplacé. La replanification a lieu à chaque cycle de l'arbre de comportement : quand le LiDAR découvre un débris, le chemin est recalculé.

**Suivi de trajectoire.** *Regulated Pure Pursuit* : le robot vise un point à 0,35 m devant lui sur le chemin, tourne d'abord sur place si l'écart d'orientation dépasse 0,5 rad, et ralentit près des obstacles et à l'approche du but. Comportements de secours : recul, rotation, attente.

**Zones.** La zone inondée est un masque *Keepout* dans les deux cartes de coûts : le planificateur ne trouve aucun chemin vers la maison n°2, qui est déclarée inaccessible et abandonnée. La zone boueuse est un masque *Speed Filter* qui limite la vitesse à 50 %.

**Comparaison.** La comparaison porte sur deux architectures complètes de localisation et cartographie (A et B), avec planificateur, contrôleur, paramètres et sûreté identiques.

## 5. Protocole, résultats et incidents
**Protocole.** Chaque essai lance une simulation neuve (Gazebo, Nav2, localisation, mission) et l'enregistre avec rosbag2. Le départ varie à chaque essai (±0,15 m, ±10°, graine fixée : mêmes départs pour A et B). Nous avons fait 10 essais pour chaque architecture, alternés A puis B, dans le même monde « après », puis 4 cas limites pour chaque architecture. Le taux de succès compte les 4 points accessibles atteints à moins de 0,5 m et le retour à la base ; le temps et la longueur sont mesurés sur la vraie pose de Gazebo ; la distance minimale aux obstacles est donnée par le LiDAR et, plus strictement, par le dégagement réel entre le contour du robot et les obstacles ; la localisation est mesurée par la RMSE de position.

**Résultats nominaux.** Les 20 missions sont complètes : 4 points sur 4, maison n°2 abandonnée à chaque fois, retour à la base, aucune collision, aucune entrée dans la zone inondée. Les écarts entre A et B sont faibles mais significatifs (test de Welch, tableau 1).

Tableau: Résultats nominaux dans le monde « après » (moyenne ± écart-type)
| Mesure (moyenne ± écart-type) | A · AMCL, carte d'avant (5) | B · SLAM (10) | p (Welch) |
| --- | --- | --- | --- |
| Missions complètes | 10 / 10 | 10 / 10 | |
| Temps de mission (s) | 133,7 ± 0,7 | 130,7 ± 0,4 | < 10⁻⁸ |
| Longueur du trajet (m) | 29,13 ± 0,12 | 29,19 ± 0,09 | 0,24 |
| Distance minimale LiDAR (m) | 0,48 ± 0,01 | 0,49 ± 0,01 | |
| Dégagement minimal réel (m) | 0,34 ± 0,01 | 0,36 ± 0,01 | 3·10⁻⁵ |
| RMSE de localisation (m) | 0,104 ± 0,004 | 0,070 ± 0,013 | 10⁻⁵ |

B localise mieux que A (0,07 contre 0,10 m) : AMCL confronte le LiDAR à une carte qui ne contient pas les dégâts, ce qui biaise légèrement son estimation, alors que le SLAM les intègre. Le chemin a la même longueur, mais B est 3 s plus rapide (2 %), probablement parce qu'une meilleure localisation demande moins de corrections à l'approche des buts. Notre hypothèse de départ (A plus rapide quand les dégâts sont légers) n'est donc pas confirmée dans ce quartier. La carte produite par B est juste à 99,5 % ± 0,3 sur les cases observées, et 94,8 % ± 3,5 de ses cases occupées correspondent à un vrai obstacle (couverture de 64 % de la grille : l'intérieur des bâtiments n'est jamais observé).

![Figure 2 : A contre B sur les six métriques (chaque point est un essai).](../results/comparaison_AB.png){16}

**Cas limites.** Le tableau 2 résume les quatre cas limites, injectés une fois pour chaque architecture.

Tableau: Comportement des deux architectures dans les cas limites
| Cas | A · AMCL | B · SLAM |
| --- | --- | --- |
| Débris qui tombe à 0,8 m devant le robot | contourné, mission complète (141 s, 0,14 m) | contourné, mission complète (146 s, 0,10 m) |
| LiDAR sous la pluie (bruit, 10 % d'échos perdus, faux échos) | mission complète, plus lente (203 s) | 2 points sur 4 et pas de retour à la base : les faux échos s'impriment dans la carte SLAM, le planificateur juge le robot « dans un obstacle » et abandonne ; robot arrêté, aucune collision |
| Coupure du LiDAR | arrêt en 1,0 s, robot immobile | arrêt en 1,1 s, robot immobile |
| Perte de localisation | arrêt en 0,1 s ; AMCL reste perdu, retour impossible, robot arrêté | arrêt en 0,1 s ; retour à la base réussi |
| Maison n°2 dans la zone inondée | abandonnée à chaque essai | abandonnée à chaque essai |

La route effondrée est présente dans tous les essais : le chemin direct par la rue centrale est coupé et les deux architectures passent par une autre rue.

![Figure 3 : carte d'avant utilisée par A, carte construite par B pendant une mission, et carte vraie après le cyclone.](../results/cartes.png){16}

**Incidents et corrections.** Les essais ont révélé plusieurs défauts, corrigés et couverts par un test : (1) fausses fermetures de boucle du SLAM dans un quartier répétitif, qui décalaient la carte de plusieurs mètres, d'où les repères dissymétriques et des critères de boucle plus stricts ; (2) les cartes de coûts ignoraient tout le LiDAR (hauteur maximale d'obstacle nulle par défaut dans Nav2 Jazzy), ce qui faisait foncer A dans les dégâts absents de sa carte ; (3) NavFn en mode A\* échouait parfois, remplacé par Smac Planner 2D ; (4) deux passages de 0,55 et 0,85 m, planifiables mais impossibles à suivre, bloquaient le robot sur l'arrêt d'urgence. Avant ces corrections, A n’atteignait que 40 à 80 % des points selon les essais.

## 6. Sûreté, limites et contributions
**Sûreté.** (1) *Collision Monitor* : arrêt si au moins 4 points LiDAR entrent dans une zone de 0,30 m devant le robot, orientée selon le sens du mouvement. (2) Perte de capteur : sans donnée LiDAR pendant plus de 1 s, le *Collision Monitor* et le superviseur imposent une vitesse nulle. (3) Perte de localisation : si la variance de position dépasse 1 m², la mission s'arrête puis le robot tente un retour à la base. (4) Journalisation et rejeu : chaque essai est enregistré avec rosbag2 (format MCAP) et rejouable avec `ros2 bag play`.

**Améliorations testées.** Deux corrections ont été ajoutées en option après les essais ci-dessus et vérifiées en simulation. (1) Un filtre du LiDAR (médiane sur 3 faisceaux, rejet des échos isolés) : sous la pluie, B atteint 4 points sur 4 et rentre (131,7 s contre 2 sur 4 sans filtre) et A finit en 134 s au lieu de 203 s ; sur 3 missions nominales, B filtré reste à 100 % avec une RMSE de 0,044 ± 0,008 m. (2) Une relocalisation globale d'AMCL (particules redistribuées sur la carte, rotation sur place) : après la perte de localisation, A retrouve sa position et rentre à la base. Ces résultats portent sur un essai par cas (3 en nominal) : ils montrent une tendance, pas une preuve statistique.

**Ce que nous concluons.** Dans ce quartier, la carte d'avant reste utilisable si la carte de coûts intègre le LiDAR en direct, mais le SLAM localise mieux, va un peu plus vite et se remet d'une perte de localisation ; en contrepartie, il est plus sensible au bruit du LiDAR, qui pollue sa carte. Nous retenons B, avec le filtre du LiDAR, qui supprime ce défaut dans nos essais.

**Limites.** Résultats en simulation seulement ; boue et eau signalées par masques ; un seul quartier ; rendu sans carte graphique sous WSL (simulation à environ 0,6 fois le temps réel, sans effet sur les mesures exprimées en temps simulé) ; en B, la perte de localisation est injectée sur la covariance publiée, elle teste donc la chaîne de sûreté et non un vrai décrochage du SLAM ; un seul essai par cas limite.

**Contributions.** Le tableau 3 répartit les rôles du groupe.

Tableau: Rôles et contributions des membres du groupe
| Rôle | Membre | Contribution (fichiers, commits) |
| --- | --- | --- |
| 1. Système, cinématique | [nom] | modèle, limites, fiche mission (`kinematics/model.py`) |
| 2. Perception, localisation | [nom] | EKF, AMCL, slam_toolbox, carte d'avant, RMSE |
| 3. Planification, commande | [nom] | Nav2, A\*, Pure Pursuit, Keepout, Speed Filter |
| 4. Simulation, intégration | [nom] | mondes, lancement, dépôt Git |
| 5. Expérimentation, sûreté | [nom] | essais, cas limites, rosbag, analyse |

## Références
- Durrant-Whyte H., Bailey T., « Simultaneous Localization and Mapping », *IEEE Robotics & Automation Magazine*, 2006.
- LaValle S., *Planning Algorithms*, Cambridge University Press, 2006.
- Macenski S. et al., documentation de Nav2 et de slam_toolbox, Open Navigation.
- OMS, Health Cluster Madagascar, bulletins sur les cyclones Fytia et Gezani, 2026.
- Pruski A., *Robotique mobile : la planification de trajectoire*, Hermès, 1996.
- Randria I., *De la planification de trajectoires à l'aide à la décision*, thèse, 2008.
