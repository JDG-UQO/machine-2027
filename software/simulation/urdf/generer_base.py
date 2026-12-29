"""Génère la base roulante PROVISOIRE : base_roulante.urdf et meshes_base/*.stl.

En attendant les fichiers de l'équipe base roulante. Tout est paramétré ci-dessous ;
après un changement :  python urdf/generer_base.py

Pour la remplacer par la vraie base, voir README.md, « Remplacer la base ».
Cotes en millimètres ici, en mètres dans les fichiers produits.
"""

import math
from pathlib import Path

import numpy as np
import trimesh
from trimesh.creation import cylinder

ICI = Path(__file__).parent
MAILLAGES = ICI / "meshes_base"

# Le robot doit tenir dans un quart de cylindre de 12 po de rayon et 12 po de haut.
RAYON_MAX = 304.8
LONGUEUR, LARGEUR = 210.0, 215.0  # hors tout ; diagonale de 300,5 mm
DESSUS = 70.0  # dessus des deux ailes, au-dessus des roues
FLANC, AILE = 68.0, 62.0  # distance au centre des flancs et du bord intérieur des ailes
# Le mât fait 304 mm avec son bras NFC : posé au ras du plancher, il reste sous les 304,8 mm.
PIED = 0.8

ROUE_DIAMETRE, ROUE_LARGEUR = 60.0, 30.0
ROUE_X = LONGUEUR / 2 - ROUE_DIAMETRE / 2 - 3
ROUE_Y = LARGEUR / 2 - ROUE_LARGEUR / 2
GALETS = 9

# Place du mât dans la base : l'arrière du pignon de levage affleure l'arrière des roues.
BRAS_X, BRAS_Y = 9.0, 0.0

# Masses supposées, en kg (aucune pesée).
MASSE_CHASSIS, MASSE_ROUE = 2.4, 0.09

# Nom de matière (aussi lu par robot.py pour le rendu) -> couleur.
COULEURS = {
    "alu": "0.72 0.74 0.77 1", "acier": "0.80 0.81 0.83 1", "noir": "0.09 0.09 0.10 1", "gris": "0.27 0.29 0.33 1",
    "caoutchouc": "0.29 0.29 0.30 1", "orange": "0.95 0.45 0.10 1", "circuit": "0.05 0.30 0.20 1",
    "rouge": "0.75 0.10 0.08 1", "etiquette": "0.90 0.90 0.88 1", "bleu": "0.16 0.33 0.62 1",
    "vert": "0.15 0.36 0.21 1", "bois": "0.75 0.62 0.41 1"}


def enveloppe(points):
    return trimesh.convex.convex_hull(np.array(points, float))


def pave(dx, dy, dz, x=0.0, y=0.0, z=0.0, chanfrein=0.7):
    """Pavé centré en x et y, posé sur la hauteur z, aux arêtes cassées pour accrocher la lumière."""
    c = min(chanfrein, min(dx, dy, dz) / 4)
    demi, points = np.array((dx, dy, dz)) / 2, []
    for signes in np.ndindex(2, 2, 2):
        for axe in range(3):
            retrait = np.full(3, c)
            retrait[axe] = 0
            points.append((np.array(signes) * 2 - 1) * (demi - retrait) + (x, y, z + dz / 2))
    return enveloppe(points)


def tube(rayon, longueur, axe, centre):
    m = cylinder(rayon, longueur, sections=40)
    m.apply_transform(trimesh.geometry.align_vectors((0, 0, 1), np.asarray(axe, float)))
    m.apply_translation(centre)
    return m


def anneau(rayon_int, rayon, longueur, centre):
    """Anneau d'axe y."""
    m = trimesh.creation.annulus(rayon_int, rayon, longueur, sections=56)
    m.apply_transform(trimesh.geometry.align_vectors((0, 0, 1), (0, 1, 0)))
    m.apply_translation(centre)
    return m


def tourner(maillage, angle):
    maillage.apply_transform(trimesh.transformations.rotation_matrix(angle, (0, 1, 0)))
    return maillage


def roue(sens):
    """Roue mecanum d'axe y : un moyeu et des galets à 45°. `sens` = +1 ou -1."""
    rayon_galet = 6.5
    entraxe = ROUE_DIAMETRE / 2 - rayon_galet
    longueur = ROUE_LARGEUR * 0.92 / math.cos(math.pi / 4) - rayon_galet
    pas = 2 * math.pi / GALETS
    flasque = ROUE_LARGEUR / 2 - 1.3
    flasques, moyeu, vis = [], [tube(8.5, ROUE_LARGEUR - 1, (0, 1, 0), (0, 0, 0))], []
    for y in (-1, 1):
        # Flasque ajouré : couronne et cinq rayons, boulons des axes de galets.
        flasques.append(anneau(17.0, 24.6, 2.4, (0, y * flasque, 0)))
        for i in range(5):
            flasques.append(tourner(pave(5.2, 2.2, 12.5, y=y * flasque, z=6.8), 2 * math.pi * i / 5))
        for i in range(GALETS):
            decale = y * sens * math.atan2(flasque - 1, entraxe)
            vis.append(tourner(tube(2.0, 1.5, (0, 1, 0), (0, y * (ROUE_LARGEUR / 2 + 0.55), 21.5)), i * pas + decale))
        vis.append(tube(3.2, 2.0, (0, 1, 0), (0, y * (ROUE_LARGEUR / 2 + 0.6), 0)))
        moyeu.append(anneau(4.6, 7.2, 1.2, (0, y * (ROUE_LARGEUR / 2 + 0.2), 0)))
    corps = [anneau(9.2, 14.5, ROUE_LARGEUR - 8, (0, 0, 0))]
    galets = []
    for i in range(GALETS):
        # Galet en forme de tonneau, pour que la roue reste ronde vue de côté.
        t = np.linspace(-1, 1, 9)
        profil = np.column_stack((rayon_galet * (1 - 0.32 * t**2), t * longueur / 2))
        galet = trimesh.creation.revolve(np.vstack(((0, profil[0, 1]), profil, (0, profil[-1, 1]))), sections=16)
        galet.update_faces(galet.nondegenerate_faces())  # triangles plats aux deux pointes
        galet.apply_transform(trimesh.geometry.align_vectors((0, 0, 1), (sens, 1, 0)))
        galet.apply_translation((0, 0, entraxe))
        galet.apply_transform(trimesh.transformations.rotation_matrix(2 * math.pi * i / GALETS, (0, 1, 0)))
        galets.append(galet)
    return {("flasques", "alu"): flasques, ("moyeu", "orange"): moyeu, ("vis", "acier"): vis,
            ("corps", "noir"): corps, ("galets", "caoutchouc"): galets}


def pieces():
    """(nom de fichier, matière) -> solides, en mm.

    Base en U : deux flancs portent les roues, une traverse basse tient le pied du mât et le
    milieu reste ouvert pour que le chariot et la pince descendent jusqu'au plancher.
    """
    haut = DESSUS - 5
    cadre, vis, plateau = [], [], []
    # À droite, la boîte du servo de sortie déborde entre les roues : le flanc y reste bas.
    montants = {1: (-96, -32, 32, 96), -1: (-96, -50, 46, 96)}
    ailes = {1: [(-LONGUEUR / 2, LONGUEUR / 2)], -1: [(-LONGUEUR / 2, -45), (41, LONGUEUR / 2)]}
    for sy in (-1, 1):
        cadre.append(pave(LONGUEUR - 6, 5, 20, y=sy * FLANC, z=12))
        cadre += [pave(9, 4, haut - 30, x=x, y=sy * FLANC, z=31) for x in montants[sy]]
        for x0, x1 in ailes[sy]:
            cadre.append(pave(x1 - x0 - 6, 5, 8, x=(x0 + x1) / 2, y=sy * FLANC, z=haut - 8.5))
            plateau.append(pave(x1 - x0, LARGEUR / 2 - AILE, 5, x=(x0 + x1) / 2, y=sy * (LARGEUR / 2 + AILE) / 2, z=haut))
            vis += [tube(2.8, 1.6, (0, 0, 1), (x, sy * (LARGEUR / 2 - 7), DESSUS + 0.7)) for x in (x0 + 8, x1 - 8)]
    # Traverse du mât, vissée sur les deux équerres du profilé, et traverse arrière.
    z = PIED + 4.05
    cadre += [pave(30, FLANC - 15.8, 5, x=BRAS_X, y=sy * (FLANC + 10.8) / 2, z=z) for sy in (-1, 1)]
    cadre += [pave(3, 30, 5, x=BRAS_X + sx * 13.4, z=z) for sx in (-1, 1)]
    cadre.append(pave(10, 2 * FLANC - 6, 13, x=-LONGUEUR / 2 + 6, z=z))
    vis += [tube(3.2, 2, (0, 0, 1), (BRAS_X, sy * 23, z + 6)) for sy in (-1, 1)]

    # Moteurs à réducteur : bride et axe côté roue, corps noir vers le centre.
    reducteurs, moteurs = [], []
    for sx in (-1, 1):
        for sy in (-1, 1):
            place = lambda y: (sx * ROUE_X, sy * y, ROUE_DIAMETRE / 2)
            reducteurs += [tube(12.5, 4, (0, 1, 0), place(FLANC + 4.7)), tube(3, 10, (0, 1, 0), place(FLANC + 11.8))]
            moteurs.append(tube(11.5, 19, (0, 1, 0), place(FLANC - 12.2)))

    # Batterie sanglée sur l'aile gauche ; platine d'électronique debout derrière elle.
    batterie = [pave(96, 34, 24, x=55, y=85, z=DESSUS, chanfrein=3)]
    sangles = [pave(9, 35.4, 24.9, x=x, y=85, z=DESSUS + 0.05, chanfrein=3.2) for x in (27, 83)]

    def carte(x, z, dx, dz, epaisseur):
        """Module vissé sur la platine : x et z du coin bas arrière, vers l'extérieur."""
        return pave(dx, epaisseur, dz, x=x + dx / 2, y=AILE + 7.6 + epaisseur / 2, z=z)

    m = {
        ("chassis_cadre", "alu"): cadre,
        ("chassis_moteurs", "noir"): moteurs,
        ("chassis_reducteurs", "acier"): reducteurs + vis,
        ("chassis_plateau", "gris"): plateau + sangles,
        ("chassis_batterie", "noir"): batterie,
        ("chassis_etiquette", "etiquette"): [pave(34, 20, 0.5, x=55, y=85, z=DESSUS + 23.9, chanfrein=0.1)],
        ("chassis_platine", "bois"): [pave(108, 6, 120, x=-50, y=AILE + 4.5, z=DESSUS)],
        # Carte des servos, ESP32, convertisseur, UBEC, interrupteur, récepteur.
        ("chassis_cartes_bleues", "bleu"): [carte(-12, 74, 15, 50, 16), carte(-86, 100, 44, 22, 18)],
        ("chassis_cartes_noires", "noir"): [carte(-100, 74, 40, 22, 16), carte(-44, 138, 48, 22, 14)],
        ("chassis_ubec", "vert"): [carte(-44, 78, 26, 54, 18)],
        ("chassis_interrupteur", "rouge"): [carte(-100, 160, 20, 20, 30)],
        # Repère visuel de l'avant.
        ("chassis_avant", "orange"): [pave(4, 34, 12, x=LONGUEUR / 2 + 0.4, y=sy * 88, z=haut - 14, chanfrein=1.5)
                                      for sy in (-1, 1)] + [pave(4, 10, 12, x=LONGUEUR / 2 - 1, y=sy * 69, z=haut - 14) for sy in (-1, 1)],
    }
    for nom, sens in (("A", 1), ("B", -1)):
        for (partie, matiere), maillages in roue(sens).items():
            m[f"roue_{nom}_{partie}", matiere] = maillages
    return m


def visuels(debut, toutes):
    """Visuels de toutes les pièces dont le nom commence par `debut`."""
    return "\n".join(f'    <visual><geometry><mesh filename="meshes_base/{nom}.stl"/></geometry>'
                     f'<material name="{matiere}"><color rgba="{COULEURS[matiere]}"/></material></visual>'
                     for nom, matiere in toutes if nom.startswith(debut))


def collisions():
    """Boîtes (x min, x max, y min, y max, z min, z max) des flancs, des traverses et des cartes."""
    l, y = LONGUEUR / 2, LARGEUR / 2
    boites = [(-l, l, AILE, y, 18, DESSUS), (41, l, -y, -AILE, 18, DESSUS), (-l, -45, -y, -AILE, 18, DESSUS),
              (-45, 41, -72, -64, 12, 32), (-l, -l + 11, -FLANC, FLANC, 5, 18),
              (-104, 4, AILE, 92, DESSUS, 190), (7, 103, 68, 102, DESSUS, 95)]
    return "\n".join(
        '    <collision><origin xyz="{:.4f} {:.4f} {:.4f}"/><geometry><box size="{:.4f} {:.4f} {:.4f}"/></geometry></collision>'
        .format(*((b[i] + b[i + 1]) / 2000 for i in (0, 2, 4)), *((b[i + 1] - b[i]) / 1000 for i in (0, 2, 4))) for b in boites)


def urdf(toutes):
    m = 1e-3
    chassis = np.array([LONGUEUR, LARGEUR - 2 * ROUE_LARGEUR - 10, DESSUS - 18]) * m
    ixx, iyy, izz = (MASSE_CHASSIS / 12 * (sum(chassis**2) - c**2) for c in chassis)
    r, l = ROUE_DIAMETRE / 2 * m, ROUE_LARGEUR * m
    roue_axe, roue_travers = MASSE_ROUE * r**2 / 2, MASSE_ROUE * (3 * r**2 + l**2) / 12

    liens = [f"""  <link name="chassis">
    <inertial><origin xyz="0 0 0.040"/><mass value="{MASSE_CHASSIS}"/><inertia ixx="{ixx:.4e}" ixy="0" ixz="0" iyy="{iyy:.4e}" iyz="0" izz="{izz:.4e}"/></inertial>
{visuels("chassis_", toutes)}
{collisions()}
  </link>
  <link name="support_bras"/>"""]
    joints = [f"""  <joint name="support_bras_fixe" type="fixed"><parent link="chassis"/><child link="support_bras"/><origin xyz="{BRAS_X * m:.4f} {BRAS_Y * m:.4f} {PIED * m:.4f}" rpy="0 0 0"/></joint>"""]
    # Galets en X vus de dessus : avant gauche et arrière droite identiques.
    for nom, sx, sy, modele in (("avant_gauche", 1, 1, "A"), ("avant_droite", 1, -1, "B"),
                                ("arriere_gauche", -1, 1, "B"), ("arriere_droite", -1, -1, "A")):
        liens.append(f"""  <link name="roue_{nom}">
    <inertial><mass value="{MASSE_ROUE}"/><inertia ixx="{roue_travers:.4e}" ixy="0" ixz="0" iyy="{roue_axe:.4e}" iyz="0" izz="{roue_travers:.4e}"/></inertial>
{visuels(f"roue_{modele}_", toutes)}
  </link>""")
        joints.append(f"""  <joint name="axe_{nom}" type="continuous"><parent link="chassis"/><child link="roue_{nom}"/><origin xyz="{sx * ROUE_X * m:.4f} {sy * ROUE_Y * m:.4f} {r:.4f}" rpy="0 0 0"/><axis xyz="0 1 0"/><limit effort="1.0" velocity="40"/></joint>""")

    entete = f"""<?xml version="1.0"?>
<!--
  Base roulante PROVISOIRE (JDG 2027, UQO), en attendant les fichiers de l'equipe base roulante.
  Fichier genere par generer_base.py : modifier le script, pas ce fichier.
  Reperes : x vers l'avant, y vers la gauche, z vers le haut, metres, radians.
  chassis      : au sol, au centre des quatre roues.
  support_bras : repere seul, pied du mat.
  axe_*        : positif = la roue avance.
  Hors tout : {LONGUEUR:.0f} x {LARGEUR:.0f} mm, base en U ouverte vers l'avant, roues mecanum de {ROUE_DIAMETRE:.0f} mm.
  Suppositions : toutes les cotes, masses et le type de roues. Les roues n'ont pas de collision : la
  simulation deplace le chassis directement (voir README.md).
-->
<robot name="base_roulante">"""
    return "\n".join([entete, *liens, *joints, "</robot>", ""])


def main():
    assert math.hypot(LONGUEUR, LARGEUR) <= RAYON_MAX, "la base ne tient plus dans la zone de départ"
    MAILLAGES.mkdir(exist_ok=True)
    toutes = pieces()
    for ancien in MAILLAGES.glob("*.stl"):
        ancien.unlink()
    for (nom, _), maillages in toutes.items():
        ensemble = trimesh.util.concatenate(maillages)
        ensemble.apply_scale(1e-3)
        assert ensemble.is_watertight, nom
        ensemble.export(MAILLAGES / f"{nom}.stl")
    (ICI / "base_roulante.urdf").write_text(urdf(toutes), encoding="utf-8")
    print(f"base_roulante.urdf : {LONGUEUR:.0f} x {LARGEUR:.0f} mm, "
          f"diagonale {math.hypot(LONGUEUR, LARGEUR):.0f} mm (maximum {RAYON_MAX:.0f})")


if __name__ == "__main__":
    main()
