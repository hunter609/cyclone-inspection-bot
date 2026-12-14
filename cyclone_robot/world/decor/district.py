"""Assemblage du quartier habillé : sol, enceinte, bâtiments, dégâts, eau, cailloux, alentours."""
import numpy as np

from . import ground
from .buildings import house, post
from .damage import damage
from .gravel import gravel
from .rules import GROUND_Z
from .sdf import Link, batch_into, box, mat, obstacle_box
from .surroundings import surroundings
from .textures import PALETTE, Textures, material_textures

MODEL_CONFIG = ('<?xml version="1.0"?>\n<model><name>quartier</name><version>1.0</version>'
                '<sdf version="1.8">model.sdf</sdf><description>Textures et maillages du quartier '
                '(générés par scripts/generate_assets.py)</description></model>\n')
MODEL_SDF = ('<?xml version="1.0"?>\n<sdf version="1.8"><model name="quartier"><static>true</static>'
             '<link name="l"/></model></sdf>\n')


class District:
    """Habille les boîtes de scenario.yaml ; ressources écrites dans models/quartier (model://quartier)."""

    def __init__(self, sc, walls, root, seed=2026):
        self.sc, self.walls, self.seed = sc, walls, seed
        self.root = root / 'models/quartier'
        (self.root / 'meshes').mkdir(parents=True, exist_ok=True)
        (self.root / 'model.config').write_text(MODEL_CONFIG)
        (self.root / 'model.sdf').write_text(MODEL_SDF)
        self.tx = Textures(self.root / 'textures', np.random.default_rng(seed))
        self.T = material_textures(self.tx)

    def scene_and_lights(self, after):
        """Ciel bleu avant ; ciel couvert et lumière plus froide après le cyclone."""
        bg = '0.58 0.63 0.68' if after else '0.66 0.78 0.90'
        sun = '0.78 0.80 0.84 1' if after else '0.98 0.93 0.84 1'
        return (f'<scene><ambient>0.45 0.46 0.48 1</ambient><background>{bg} 1</background>'
                '<shadows>true</shadows><grid>false</grid><sky></sky></scene>'
                '<light type="directional" name="soleil"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>'
                f'<diffuse>{sun}</diffuse><specular>0.3 0.3 0.3 1</specular>'
                '<direction>-0.45 0.35 -0.82</direction></light>'
                '<light type="directional" name="ciel"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>'
                '<diffuse>0.22 0.24 0.28 1</diffuse><specular>0 0 0 1</specular>'
                '<direction>0.5 -0.4 -0.75</direction></light>')

    def models(self, after):
        prefix = 'apres' if after else 'avant'
        for old in (self.root / 'meshes').glob(f'lot_{prefix}_*.obj'):
            old.unlink()
        batch_into(self.root / 'meshes', prefix)     # décor fusionné en quelques maillages
        rng = np.random.default_rng(self.seed + (11 if after else 10))
        out = [self._ground(after), *self._walls(after)]
        colors = list(PALETTE)
        for k, (name, b) in enumerate(self.sc['buildings'].items()):
            link = Link(name)
            if name.startswith('b'):
                torn = after and name in self.sc['decor'].get('toits_arraches', [])
                house(self, link, name, b, after, rng, damaged_roof=torn, color=colors[k % len(colors)])
            else:
                post(self, link, b, 'pilier' if name.startswith('pilier') else 'auvent')
            out.append(link.sdf())
        out += self._markers()
        if after:
            for name, b in self.sc['damage'].items():
                link = Link(name)
                damage(self, link, name, b, rng)
                out.append(link.sdf())
            out.append(self._flood_water(rng))
        stones = Link('cailloux')
        gravel(self, stones, after, rng)
        out.append(stones.sdf())
        out.append(surroundings(self, after, rng))
        return out

    def _ground(self, after):
        """Plan de collision (herbe au-delà) + sol peint du quartier, sans collision."""
        name = 'sol_apres' if after else 'sol_avant'
        rng = np.random.default_rng(self.seed + (1 if after else 0))
        (gx0, gx1, gy0, gy1), col, normal, rough = ground.paint(self.sc, after, rng)
        albedo = self.tx.save(col, name + '.jpg', 92)
        normal = self.tx.save(normal, name + '_n.png')
        rough = self.tx.save(rough, name + '_r.png')
        painted = Link('sol_quartier')
        painted.visual(f'<plane><normal>0 0 1</normal><size>{gx1 - gx0:.4f} {gy1 - gy0:.4f}</size></plane>',
                       ((gx0 + gx1) / 2, (gy0 + gy1) / 2, GROUND_Z, 0, 0, 0),
                       mat(albedo, rough=1.0, normal=normal, rough_map=rough, spec=0.2), shadows=False)
        plane = '<plane><normal>0 0 1</normal><size>30 30</size></plane>'
        return ('<model name="sol"><static>true</static><link name="l">'
                f'<collision name="c"><geometry>{plane}</geometry></collision>'
                f'<visual name="v"><geometry>{plane}</geometry>{mat(self.T["herbe"], rough=0.95)}</visual>'
                '</link></model>' + painted.sdf())

    def _walls(self, after):
        """Enceinte en parpaings + chaperon (au-dessus du LiDAR) + poteaux d'angle (hors de sa vue).

        Une seule collision par mur ; le visuel est découpé en panneaux d'environ 1 m, jointifs
        (le LiDAR voit la même surface), pour que la texture garde l'échelle réelle des blocs.
        """
        out = []
        blocks = mat(self.T['parpaing_sale' if after else 'parpaing'], rough=0.9)
        for name, b in self.walls.items():
            link = Link(name)
            x0, x1, y0, y1, h = b
            link.collision(box(x1 - x0, y1 - y0, h), ((x0 + x1) / 2, (y0 + y1) / 2, h / 2, 0, 0, 0))
            along_x = x1 - x0 > y1 - y0
            lo, hi = (x0, x1) if along_x else (y0, y1)
            n = max(1, round(hi - lo))
            step = (hi - lo) / n
            for k in range(n):
                a = lo + k * step
                seg = (a, a + step, y0, y1, h) if along_x else (x0, x1, a, a + step, h)
                obstacle_box(link, seg, blocks, collide=False)
            link.visual(box(x1 - x0 + 0.05, y1 - y0 + 0.05, 0.04),
                        ((x0 + x1) / 2, (y0 + y1) / 2, h + 0.02, 0, 0, 0), mat(self.T['beton'], rough=0.9))
            out.append(link.sdf())
        bx0, bx1, by0, by1 = self.sc['bounds']
        corners = Link('angles_enceinte')
        for x in (bx0 - 0.05, bx1 + 0.05):          # carré exact entre deux murs, hors du quartier
            for y in (by0 - 0.05, by1 + 0.05):
                corners.visual(box(0.1, 0.1, 0.68), (x, y, 0.34, 0, 0, 0), mat(self.T['beton'], rough=0.9))
        out.append(corners.sdf())
        return out

    def _markers(self):
        """Repères verts des points d'intérêt et de la base (repris dans la vidéo)."""
        out = []
        for p in self.sc['pois'] + [{'name': 'base', 'x': 0.0, 'y': 0.0}]:
            link = Link(f"repere_{p['name']}")
            link.visual(box(0.24, 0.24, 0.002), (p['x'], p['y'], GROUND_Z + 0.002, 0, 0, 0),
                        mat(color=(0.1, 0.8, 0.1), rough=0.6), shadows=False)
            out.append(link.sdf())
        return out

    def _flood_water(self, rng):
        """Eau boueuse semi-transparente (3,5 cm, sous le LiDAR) et débris flottants."""
        fl = self.sc['flood']
        water = Link('zone_inondee')
        water.visual(box(fl[1] - fl[0], fl[3] - fl[2], 0.004), ((fl[0] + fl[1]) / 2, (fl[2] + fl[3]) / 2, 0.035, 0, 0, 0),
                     mat(color=(0.17, 0.19, 0.14), rough=0.12, metal=0.0, spec=0.6, normal=self.T['eau_n']),
                     transparency=0.2, shadows=False)
        for _ in range(10):
            water.visual(box(rng.uniform(0.08, 0.25), rng.uniform(0.03, 0.08), 0.01),
                         (rng.uniform(fl[0] + 0.2, fl[1] - 0.2), rng.uniform(fl[2] + 0.2, fl[3] - 0.2), 0.04,
                          0, 0, rng.uniform(0, 6.3)), mat(self.T['bois'], rough=0.8))
        return water.sdf()
