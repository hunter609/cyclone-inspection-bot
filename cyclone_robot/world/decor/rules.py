"""Règle d'or du décor : il ne change rien à ce que mesure le LiDAR.

Ainsi les cartes et les essais déjà enregistrés restent valables.
  * Le LiDAR balaie un plan horizontal à LIDAR_Z du sol. Dans les rues, tout ajout reste
    sous LOW_H : cailloux, gravats, branches, tôles à plat ; trous, fissures et flaques
    sont peints dans la texture du sol (relief simulé par une carte de normales).
  * Chaque obstacle garde sa boîte de collision, et son visuel principal occupe exactement
    la même boîte dans la bande du LiDAR. Les ornements sont au-dessus (toits, fenêtres
    hautes, feuillage) ou dans l'emprise de l'obstacle (portes : 4 mm, sous le bruit du LiDAR).
  * Hors de l'enceinte, cachée au LiDAR par les murs, le décor est libre.

test/test_world_decor.py vérifie ces règles sur les mondes générés.
"""
from ...common.robot import LIDAR_HEIGHT

LIDAR_Z = LIDAR_HEIGHT
LOW_H = 0.08         # m : hauteur maximale du décor posé dans les rues
HIGH_MIN = 0.17      # m : bas minimal d'un ornement qui dépasse de l'emprise d'un obstacle
GROUND_Z = 0.003     # m : sol texturé, juste au-dessus du plan de collision
PPM = 150            # pixels par mètre de la texture du sol (6,7 mm par pixel)
MARGIN = 0.6         # m : bande de sol texturé hors de l'enceinte
URI = 'model://quartier'
