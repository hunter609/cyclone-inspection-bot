# Démo de 8 minutes : texte à dire

La vidéo `results/demo.mp4` est muette. Chaque membre dit sa partie pendant qu'elle défile, ou l'enregistre
par-dessus. Les temps sont indicatifs ; parler calmement, environ 130 mots par minute.

## Membre 1 · Système et cinématique (0:00 – 1:37)
**Titre (0:00).** Bonjour. Notre projet simule un robot terrestre qui inspecte un quartier de Toamasina après un
cyclone, et pose une question pratique aux secours : peut-on se fier à la carte d'avant ?

**Contexte (0:12).** En février 2026, les cyclones Fytia et Gezani ont touché plus de 681 000 personnes. Après le
passage, les rues sont bloquées par des débris, des murs et des arbres, et certaines zones sont inondées. Les
drones voient d'en haut ; notre robot vérifie au sol si l'on peut réellement passer.

**Mission (0:37).** Le robot part de la base, inspecte l'école, la maison 1, le pont, le centre de santé et la
maison 2, puis revient. Il doit atteindre chaque point à moins de cinquante centimètres, sans collision, sans
jamais entrer dans la zone inondée. La maison 2 est volontairement dans l'eau : le robot doit l'abandonner.

**Plateforme (1:07).** Nous utilisons un TurtleBot3 Waffle simulé, un robot différentiel. Sa vitesse linéaire est
la moyenne des vitesses des deux roues multipliée par le rayon ; sa rotation vient de leur différence divisée
par l'entraxe. Il ne peut pas se déplacer latéralement, et ne dépasse pas 0,26 mètre par seconde.

## Membre 4 · Simulation et intégration (1:37 – 2:32)
**Architecture (1:37).** Tout tourne sous ROS 2 Jazzy avec Nav2 et Gazebo Harmonic. Les capteurs sont fusionnés
par un filtre de Kalman étendu, puis viennent la localisation, le planificateur A*, le contrôleur Pure Pursuit et
le Collision Monitor. Seule la localisation change entre nos deux architectures. Tout se lance en une commande.

**Mondes (2:07).** Nous avons généré deux versions du même quartier à partir d'un seul fichier : avant et après le
cyclone. Après, on trouve une route effondrée, un mur effondré, un arbre couché, des débris, une zone inondée
interdite et une zone boueuse où la vitesse est réduite de moitié.

## Membre 2 · Perception et localisation (2:32 – 4:12)
**Architecture B (2:32).** Voici un vrai essai, rejoué depuis son enregistrement rosbag. En B, le robot n'a aucune
carte : il la construit en direct avec slam_toolbox. Les points rouges sont les mesures du LiDAR, la ligne orange
le trajet réel. Arrivé à la maison 2, le planificateur ne trouve aucun chemin autorisé : le point est abandonné
proprement et le robot rentre.

**Architecture A (3:27).** En A, le robot se localise avec AMCL sur la carte construite avant le cyclone. Il
connaît tout le quartier dès le départ, mais cette carte ne contient aucun dégât : il les découvre avec le LiDAR
et les ajoute en cours de route.

## Membre 5 · Expérimentation et sûreté (4:12 – 5:47)
**Débris (4:12).** Premier cas limite : un débris apparaît devant le robot pendant la mission. Il replanifie et le
contourne, ou s'arrête si l'obstacle est trop proche.

**Pluie (4:32).** Deuxième cas : on ajoute du bruit, des échos perdus et de faux échos au LiDAR, comme sous la
pluie.

**Coupure (4:52).** Troisième cas : le LiDAR se coupe. En moins d'une seconde, le robot s'arrête, et l'arrêt est
enregistré.

**Localisation (5:12).** Dernier cas : l'estimation de position devient très incertaine. Le superviseur arrête la
mission, puis le robot tente de rentrer à la base.

**Bilan (5:32).** Les deux architectures évitent le débris et s'arrêtent en une seconde quand le LiDAR se coupe.
Sous la pluie, A finit la mission alors que B manque deux points et ne rentre pas : les faux échos
s'impriment dans sa carte. Il reste arrêté, sans collision.
Après une perte de localisation, seul B parvient à rentrer à la base.

## Membre 3 · Planification, commande et résultats (5:47 – 7:46)
**Résultats (5:47).** Nous avons fait dix essais complets pour chaque architecture, dans le même monde, avec un départ
légèrement différent à chaque fois. Les vingt missions sont complètes, sans aucune collision. B met 131 secondes
contre 134 pour A, pour un trajet identique de 29 mètres.

**Graphiques (6:09).** Chaque point est un essai. La différence la plus nette est la localisation : 7 centimètres
d'erreur pour B, 10 pour A, car la carte d'avant ne contient pas les dégâts. Les écarts sont faibles mais
statistiquement significatifs.

**Trajectoires et cartes (6:27).** Les trajectoires réelles montrent les détours imposés par les dégâts. À droite,
la carte construite par B ressemble à la carte vraie, alors que la carte d'avant ne contient aucun débris.

**Sûreté et limites (7:03).** Le robot s'arrête si un obstacle entre à moins de trente centimètres devant lui,
ou si le LiDAR se tait plus d'une seconde. Nos limites : tout est simulé, l'eau et la boue sont signalées par des
masques, et chaque cas limite n'est joué qu'une fois.

**Conclusion (7:28).** Nous avons une chaîne complète et mesurée, de la perception jusqu'à l'action, reproductible
en une commande. Dans notre quartier, la carte d'avant reste utilisable, mais le SLAM localise mieux et se
remet d'une perte de localisation : nous retenons B, en filtrant mieux le LiDAR sous la pluie. Merci.

## Questions probables
- Pourquoi A* et pas Dijkstra ? Même chemin optimal, mais A* explore moins grâce à l'heuristique ; NavFn échouait.
- Que fait AMCL face aux dégâts ? Il les traite comme des mesures aberrantes ; la localisation tient tant que
  les bâtiments restent visibles.
- Comment mesurez-vous l'erreur de localisation ? Pose estimée (map → base_footprint) contre vraie pose de Gazebo.
- Pourquoi la maison 2 n'est pas un échec ? Elle est inaccessible par conception ; l'abandonner est le bon comportement.
