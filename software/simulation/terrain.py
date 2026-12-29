"""Terrain du Défi Machine 2027 dans Genesis : stations, ressources, sol et éclairage.

La disposition se règle dans terrain.toml ; urdf/generer_terrain.py en fait les fichiers.
"""

import math
import subprocess
import sys
import tomllib
from pathlib import Path

import genesis as gs
import numpy as np

ICI = Path(__file__).parent
DISPOSITION, GENERATEUR = ICI / "terrain.toml", ICI / "urdf/generer_terrain.py"
FICHIER, MAILLAGES = ICI / "urdf/terrain.urdf", ICI / "urdf/meshes_terrain"

PO = 0.0254
LONG, LARGE, RIVIERE = 96 * PO, 48 * PO, 12 * PO
SOL = -5.75 * PO  # sol de la salle, sous le plancher
FOND = (0.082, 0.090, 0.102)

lumiere = gs.options.vis.DirectionalLight
RENDU = dict(
    ambient_light=(0.27, 0.28, 0.31), background_color=FOND, shadow=True,
    lights=[lumiere(dir=(0.45, -0.35, -1.0), color=(1.0, 0.96, 0.90), intensity=3.0),
            lumiere(dir=(-0.80, 0.50, -0.45), color=(0.78, 0.87, 1.0), intensity=1.0)])


def depart(section):
    """x, y et lacet du robot dans le quart de cercle, dos à une paroi.

    Le côté droit est contre l'autre paroi : c'est la seule orientation où le bout du rail de
    sortie, à droite du mât, reste dans le rayon de 12 po.
    """
    arriere, cote = 0.1065, 0.1095  # du centre de la base aux parois, avec 1,5 à 2 mm de jeu
    if section == 1:
        return cote, -arriere, -math.pi / 2
    return arriere, -(2 * LARGE + RIVIERE) + cote, 0.0


def dans_la_riviere(points):
    """Vrai si un des points (x, y) est au-dessus du vide entre les deux sections."""
    return any(-(LARGE + RIVIERE) < y < -LARGE and 0 < x < LONG for x, y in points)


def ajouter(scene, section):
    """Ajoute le terrain ; rend les ressources mobiles, celles de la section du robot."""
    if not FICHIER.exists() or FICHIER.stat().st_mtime < max(f.stat().st_mtime for f in (DISPOSITION, GENERATEUR)):
        subprocess.run([sys.executable, GENERATEUR], check=True)
    plan = tomllib.loads(DISPOSITION.read_text(encoding="utf-8"))

    image = gs.textures.ImageTexture(image_path=str(MAILLAGES / "sol.png"))
    scene.add_entity(gs.morphs.Plane(pos=(LONG / 2, -LARGE - RIVIERE / 2, SOL), plane_size=(12, 12), tile_size=(12, 12)),
                     surface=gs.surfaces.Default(diffuse_texture=image, roughness=0.9))
    scene.add_entity(gs.morphs.URDF(file=str(FICHIER), fixed=True), material=gs.materials.Rigid(friction=0.6))

    def poser(nom, x, y, z, lacet=0.0, roulis=0.0):
        return scene.add_entity(
            gs.morphs.URDF(file=str(MAILLAGES / f"{nom}.urdf"), pos=(x * PO, y * PO, z * PO), euler=(roulis, 0, lacet)),
            material=gs.materials.Rigid(friction=0.8))

    alea = np.random.default_rng(3)
    surface, quantites = plan["zones"]["surface_po"], plan["ressources"]
    objets = []
    if section == 1:
        # Huit colonnes sur deux rangées, puis un deuxième étage ; ceux de métal mêlés aux autres.
        noms = ["ballot"] * quantites["ballots"] + ["ballot_metal"] * quantites["ballots_metal"]
        for i, k in enumerate(alea.permutation(len(noms))):
            etage, reste = divmod(i, 16)
            objets.append(poser(f"{noms[k]}_{i % 3 + 1}", 1.65 + 2.9 * (reste // 2) + alea.uniform(-0.08, 0.08),
                                1.55 + 2.6 * (reste % 2) + alea.uniform(-0.08, 0.08),
                                surface + 1.03 + 2.08 * etage, alea.uniform(-4, 4)))
    else:
        for i in range(quantites["poches"]):
            etage, reste = divmod(i, 14)
            objets.append(poser(f"poche_{('rouge', 'bleue', 'jaune')[alea.integers(3)]}", 2.1 + 3.25 * (reste // 2),
                                -108 - 1.75 - 2.8 * (reste % 2), surface + 0.39 + 0.77 * etage, alea.uniform(-3, 3)))
        # Un rouleau déjà sorti de la machine à papier.
        machine = plan["machine_a_papier"]
        objets.append(poser("rouleau", machine["x"], -machine["y"] - 19.6, 2.25 + 3.25 / 2, roulis=90, lacet=90))
    return objets
