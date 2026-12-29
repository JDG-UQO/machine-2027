"""URDF du chariot élévateur. Les STL du ZIP sont en position d'impression, en mm.

Repère du mât : origine au pied, au centre du profilé ; x avant, y gauche, z haut.
Chaque pièce imprimée est remise à sa place dans le repère de son lien, puis exportée
en mètres. Les pièces achetées (servos, rail, profilé, cartes) sont des volumes simples.
Les cotes viennent des STL et de l'assemblage CAO ; celles des pièces achetées sont à
environ 2 mm près.
"""
import io
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import trimesh
from trimesh.creation import box, cylinder

ICI = Path(__file__).parent
ZIP = ICI / "modeles/Chariot_simplifie_impression.zip"
COULEURS = {
    "acier": "0.62 0.65 0.70", "alu": "0.70 0.74 0.79", "sarcelle": "0.12 0.44 0.47",
    "orange": "0.88 0.48 0.18", "ivoire": "0.91 0.89 0.85", "sable": "0.85 0.79 0.66",
    "noir": "0.12 0.13 0.16", "gris": "0.25 0.26 0.29", "caoutchouc": "0.13 0.16 0.19",
    "bleu": "0.20 0.42 0.72", "bleu_clair": "0.27 0.54 0.85", "laiton": "0.72 0.57 0.20",
    "rouge": "0.70 0.20 0.17",
}

# --- Cotes d'assemblage, chariot en butée basse et pince rentrée (mm) -------------------
MAT = 300.0             # profilé 2020
JONCTION = 164.24       # joint des deux crémaillères : 300 - 135,76
PIGNON_X = -69.0        # denture à x = -25, plus le rayon primitif de 44
PIGNON_Z = JONCTION - 34 * math.pi  # creux de la crémaillère, à un pas entier du joint
CONSOLE = np.array((40.0, -44.8, 34.4))  # origine du STL 03
RAIL_Z = CONSOLE[2] + 39.0  # trous du rail MGN12 dans la console
SERVO_SORTIE = CONSOLE + (-30.0, 0.0, 16.5)  # arbre du DS3218
MANIVELLE, TRINGLE = 40.0, 70.0  # entraxes : la sortie va de 30 à 110 mm de l'arbre
BERCEAU_X = SERVO_SORTIE[0] + (TRINGLE - MANIVELLE) + 6.0
POIGNET_Z = RAIL_Z - 58.0 + 13.0  # axe du poignet au-dessus du pied du mât


def bielle(sortie_mm):
    """Angles (manivelle, tringle) en radians pour une sortie donnée.

    La manivelle part de l'horizontale arrière (0) et fait un demi-tour par le haut.
    L'angle de la tringle est mesuré par rapport à la manivelle.
    """
    d = min(MANIVELLE + TRINGLE, max(TRINGLE - MANIVELLE, TRINGLE - MANIVELLE + sortie_mm))
    leve = math.acos(min(1.0, max(-1.0, (MANIVELLE**2 + d * d - TRINGLE**2) / (2 * MANIVELLE * d))))
    descente = math.asin(min(1.0, MANIVELLE * math.sin(leve) / TRINGLE))
    return math.pi - leve, leve + descente


def metres(xyz):
    return " ".join(f"{x/1000:.8g}" for x in xyz)


def lien(robot, nom, grammes, cotes, centre=(0, 0, 0)):
    # Inertie approximée par celle d'un pavé, faute de pesées.
    element = ET.SubElement(robot, "link", name=nom)
    inertie = ET.SubElement(element, "inertial")
    masse = grammes / 1000
    a, b, c = (np.array(cotes) / 1000)**2 * masse / 12
    ET.SubElement(inertie, "origin", xyz=metres(centre))
    ET.SubElement(inertie, "mass", value=str(masse))
    ET.SubElement(inertie, "inertia", ixx=str(b+c), iyy=str(a+c), izz=str(a+b), ixy="0", ixz="0", iyz="0")
    return element


def axe(robot, nom, parent, enfant, origine, direction, limites, effort, vitesse, rotation=False):
    joint = ET.SubElement(robot, "joint", name=nom, type="revolute" if rotation else "prismatic")
    ET.SubElement(joint, "parent", link=parent.get("name"))
    ET.SubElement(joint, "child", link=enfant.get("name"))
    ET.SubElement(joint, "origin", xyz=metres(origine))
    ET.SubElement(joint, "axis", xyz=direction)
    ET.SubElement(joint, "limit", lower=str(limites[0]), upper=str(limites[1]),
                  effort=str(effort), velocity=str(vitesse))


def collision(parent, centre, dimensions):
    elem = ET.SubElement(parent, "collision")
    ET.SubElement(elem, "origin", xyz=metres(centre))
    ET.SubElement(ET.SubElement(elem, "geometry"), "box", size=metres(dimensions))


def pave(x, y, z):
    """Pavé donné par ses bornes (min, max) sur chaque axe."""
    bornes = np.array((x, y, z), float)
    forme = box(np.ptp(bornes, axis=1))
    forme.apply_translation(bornes.mean(axis=1))
    return forme


def rond(rayon, debut, fin, segments=40):
    """Cylindre plein entre deux points."""
    return cylinder(rayon, segment=(debut, fin), sections=segments)


def profile_2020(longueur):
    """Profilé en V : quatre coins, une âme et les rainures entre les deux."""
    morceaux = [pave((-4, 4), (-4, 4), (0, longueur))]
    for sx in (-1, 1):
        for sy in (-1, 1):
            morceaux.append(pave(sorted((3.1 * sx, 10 * sx)), sorted((8.2 * sy, 10 * sy)), (0, longueur)))
            morceaux.append(pave(sorted((8.2 * sx, 10 * sx)), sorted((3.1 * sy, 8.2 * sy)), (0, longueur)))
            morceaux.append(pave(sorted((3.0 * sx, 8.2 * sx)), sorted((3.0 * sy, 8.2 * sy)), (0, longueur)))
    return morceaux


def plat_perce(longueur, largeur, epaisseur):
    """Biellette à bouts ronds : axe à l'origine, l'autre en x = longueur, épaisseur suivant y."""
    r = largeur / 2
    return [pave((0, longueur), (0, epaisseur), (-r, r)),
            rond(r, (0, 0, 0), (0, epaisseur, 0)), rond(r, (longueur, 0, 0), (longueur, epaisseur, 0))]


def generer(config, dossier=ICI / "urdf"):
    c, p = config["chariot"], config["pince"]
    hauteur, course = c["course_levage_mm"], c["course_sortie_mm"]
    rl, rp = c["rayon_levage_mm"], p["rayon_pignon_mm"]
    mini, maxi = p["ouverture_mm"]
    if not (0 < hauteur <= min(202, rl * math.radians(270)) and 0 < course <= 2 * MANIVELLE
            and 3 <= mini < maxi <= 95 and rp > 0):
        raise ValueError("Course incompatible avec le chariot élévateur")
    robot = ET.Element("robot", name="chariot_elevateur")
    maillages = dossier / "meshes_chariot"
    maillages.mkdir(exist_ok=True, parents=True)
    date = max(Path(__file__).stat().st_mtime, ZIP.stat().st_mtime, (ICI / "config.toml").stat().st_mtime)

    with ZipFile(ZIP) as z:
        pieces = {(Path(n).parent.name, int(Path(n).name[:2])): z.read(n)
                  for n in z.namelist() if n.endswith(".stl")}

    def visuel(parent, nom, couleur, pos, piece, axes=(1, 2, 3), tour=0.0):
        """`piece` : clé d'un STL du ZIP ou liste de solides. `axes` : où vont ses x, y, z.

        `tour` : rotation en radians autour de son z, avant de la mettre en place.
        """
        fichier = maillages / (nom + ".stl")
        if not fichier.exists() or fichier.stat().st_mtime < date:
            if isinstance(piece, tuple):
                solide = trimesh.load(io.BytesIO(pieces[piece]), file_type="stl")
            else:
                solide = trimesh.util.concatenate(piece)
            transform = np.zeros((4, 4))
            transform[3, 3] = 1
            for i, a in enumerate(axes):
                transform[abs(a)-1, i] = np.sign(a)
            if np.linalg.det(transform) < 0:
                raise ValueError(f"{nom} : orientation en miroir")
            solide.apply_transform(transform @ trimesh.transformations.rotation_matrix(tour, (0, 0, 1)))
            solide.apply_translation(pos)
            solide.apply_scale(0.001)
            solide.export(fichier)
        v = ET.SubElement(parent, "visual")
        ET.SubElement(ET.SubElement(v, "geometry"), "mesh", filename=f"meshes_chariot/{fichier.name}")
        ET.SubElement(ET.SubElement(v, "material", name=couleur), "color", rgba=COULEURS[couleur]+" 1")

    zero = (0, 0, 0)

    # --- Mât fixe : profilé, crémaillère à l'arrière, équerres, bras du lecteur NFC -------
    mat = lien(robot, "mat", 420, (60, 40, MAT), (10, 0, MAT / 2))
    visuel(mat, "profile", "alu", zero, profile_2020(MAT))
    visuel(mat, "equerres", "acier", zero, [
        forme for s in (-1, 1) for forme in (pave((-9, 9), sorted((10*s, 13*s)), (0, 24)),
                                             pave((-9, 9), sorted((10*s, 32*s)), (0, 4)))])
    # Dents vers l'arrière, dos collé au profilé. Au joint, chaque morceau finit par un demi-creux.
    for num, z in [(5, JONCTION - 139.24/2), (6, JONCTION + 135.76/2)]:
        visuel(mat, f"cremaillere_{num}", "ivoire", (-18, -5, z), ("mat", num), (-3, -1, 2))
    visuel(mat, "bras_nfc", "alu", zero, [pave((-10, 153), (-10, 10), (MAT, MAT + 4))])
    visuel(mat, "barrette_led", "noir", zero, [pave((40, 92), (-5, 5), (MAT - 2, MAT))])
    visuel(mat, "entretoises", "laiton", zero, [rond(3, (x, 0, 261.6), (x, 0, MAT), 6) for x in (101, 141)])
    visuel(mat, "lecteur_nfc", "rouge", zero, [pave((99.5, 142.5), (-20, 20), (260, 261.6))])
    collision(mat, (-8, 0, MAT/2), (36, 20, MAT))
    collision(mat, (83, 0, MAT + 2), (146, 20, 4))
    collision(mat, (121, 0, 280), (43, 40, 40))

    # --- Chariot : tout ce qui monte. Origine sur l'axe du mât, à la hauteur du pignon -----
    chariot = lien(robot, "chariot", 330, (185, 110, 72), (5, -5, 0))
    axe(robot, "levage", mat, chariot, (0, 0, PIGNON_Z), "0 0 1", (0, hauteur/1000),
        3.14 * 1000/rl, c["vitesse_levage_mm_s"]/1000)
    base = np.array((0, 0, -PIGNON_Z))
    visuel(chariot, "plaque_galets", "noir", zero, [pave((19, 22), (-33, 33), (-33, 33))] + [
        forme for y in (-19.5, 19.5) for z in (-21, 21)
        for forme in (rond(8.5, (-5, y, z), (5, y, z)), rond(11.9, (-2.5, y, z), (2.5, y, z)), rond(4, (5, y, z), (19, y, z)))])
    visuel(chariot, "etrier", "sarcelle", (PIGNON_X + 35.5, 21.8, 4), ("mat", 2), (1, -3, 2))
    visuel(chariot, "ds3235", "gris", (PIGNON_X, 0, 0), [
        pave((-10, 10), (16, 53), (-10, 30)), pave((-10, 10), (24, 26.3), (-17.5, 37.5)), rond(9, (0, 4, 0), (0, 16, 0))])
    visuel(chariot, "console", "sarcelle", CONSOLE + base, ("mat", 3))
    visuel(chariot, "ds3218", "gris", CONSOLE + base, [
        pave((-60.2, -19.8), (-62, -23), (6.4, 26.6)), pave((-67.3, -12.7), (-37.3, -34.8), (6.5, 26.5)),
        rond(6, (-30, -23, 16.5), (-30, -15, 16.5))])
    visuel(chariot, "rail_sortie", "acier", CONSOLE + base, [pave((-14, 136), (3.8, 11.8), (33, 45))])
    collision(chariot, (12, 0, 0), (28, 66, 66))
    collision(chariot, (-33, 38, 4), (118, 32, 72))
    collision(chariot, CONSOLE + base + (-45, -30, 14.5), (70, 64, 29))
    collision(chariot, CONSOLE + base + (0, 1.8, 40), (160, 4, 32))
    collision(chariot, CONSOLE + base + (61, 7.8, 39), (150, 8, 12))

    grand = lien(robot, "roue_levage", 39, (90, 8, 90))
    axe(robot, "pignon_levage", chariot, grand, (PIGNON_X, 0, 0), "0 1 0", (0, hauteur/rl), 3.14,
        c["vitesse_levage_mm_s"]/rl, True)
    # Un demi-pas de rotation met une dent du pignon dans un creux de la crémaillère.
    visuel(grand, "pignon_88", "orange", (0, -4, 0), ("mat", 1), (3, 1, 2), math.pi / 88)
    # Une boîte tournante coincerait ses coins dans la crémaillère.
    disque = ET.SubElement(grand, "collision")
    ET.SubElement(disque, "origin", xyz="0 0 0", rpy=f"{math.pi / 2} 0 0")
    ET.SubElement(ET.SubElement(disque, "geometry"), "cylinder", radius="0.042", length="0.008")

    # --- Sortie : le DS3218 pousse le berceau par une manivelle et une tringle -------------
    tours = [bielle(course * i / 200) for i in range(201)]
    manivelle = lien(robot, "manivelle", 8, (50, 5, 11), (-MANIVELLE/2, 0, 0))
    axe(robot, "manivelle", chariot, manivelle, SERVO_SORTIE + base, "0 1 0",
        (0, max(t[0] for t in tours) + 1e-6), 1.8, 6, True)
    visuel(manivelle, "manivelle", "bleu", (0, -14.2, 0), plat_perce(MANIVELLE, 11, 4.5), (-1, 2, -3))
    tringle = lien(robot, "tringle", 9, (80, 4, 10), (-TRINGLE/2, 0, 0))
    axe(robot, "tringle", manivelle, tringle, (-MANIVELLE, 0, 0), "0 1 0",
        (0, math.pi + 1e-6), 1.8, 12, True)
    visuel(tringle, "tringle", "bleu_clair", (0, -9.4, 0), plat_perce(TRINGLE, 9.5, 4), (-1, 2, -3))

    berceau = lien(robot, "berceau", 75, (45, 55, 75), (0, 8, 24))
    axe(robot, "sortie", chariot, berceau, (BERCEAU_X, 0, POIGNET_Z - PIGNON_Z), "1 0 0",
        (0, course/1000), 18, c["vitesse_sortie_mm_s"]/1000)
    # Origine du berceau : l'axe du poignet, dans le plan médian de la pièce.
    visuel(berceau, "berceau", "sable", (0, -18, -13), ("mat", 4), (2, -1, 3))
    visuel(berceau, "poignet_mg90s", "bleu", zero, [
        pave((-3, 21), (-6.1, 6.1), (-6, 16.8)), pave((19, 21.5), (-6.1, 6.1), (-11, 21.8)), rond(5.5, (21, 0, 0), (25.5, 0, 0))])
    visuel(berceau, "patin_mgn12", "acier", (3.7, 0, 45), [pave((-22.7, 22.7), (-38, -28), (-13.5, 13.5))])
    collision(berceau, (3, 12, 5), (32, 30, 35))
    collision(berceau, (3.7, -31, 42), (46, 14, 33))

    # --- Pince v2.2, montée sur le MG90S du poignet ---------------------------------------
    pince = lien(robot, "pince", 35, (48, 70, 51), (26, 0, 0))
    axe(robot, "poignet", berceau, pince, (26, 0, 0), "1 0 0", (-math.pi/2, math.pi/2),
        0.22, math.radians(c["vitesse_poignet_deg_s"]), True)

    def v22(n):
        return ("pince_v2_2", n)
    visuel(pince, "cadre", "ivoire", (47.5, 0, 0), v22(1), (2, -3, -1))
    visuel(pince, "adaptateur", "sarcelle", zero, v22(6), (2, 3, 1))
    visuel(pince, "goupille", "orange", (4, 18, 0), v22(7), (2, -3, -1))
    visuel(pince, "pince_mg90s", "bleu", zero, [pave((8, 32), (-6, 16), (-6, 6))])
    collision(pince, (23.75, 0, 0), (47.5, 70, 50.6))
    petit = lien(robot, "roue_pince", 4, (8, 34, 34))
    axe(robot, "pignon_pince", pince, petit, (43, 0, 0), "-1 0 0",
        (0, (maxi-mini)/(2*rp)), 0.22, p["vitesse_rapide_mm_s"]/(2*rp), True)
    visuel(petit, "pignon_32", "orange", zero, v22(3), (2, -3, -1))

    for sens, cote in [(1, "gauche"), (-1, "droite")]:
        doigt = lien(robot, "doigt_"+cote, 8, (45, 28, 32), (0, sens*6, 0))
        axe(robot, "machoire_"+cote, pince, doigt, (65.9, 0, 0), f"0 {sens} 0",
            (mini/2000, maxi/2000), 0.22*1000/(2*rp), p["vitesse_rapide_mm_s"]/2000)
        visuel(doigt, "doigt_"+cote, "orange", (0, 2*sens, 2*sens), v22(4), (1, -3*sens, 2*sens))
        visuel(doigt, "tpu_"+cote, "caoutchouc", (3, 2*sens, 0), v22(5), (1, 3*sens, -2*sens))
        visuel(doigt, "rack_"+cote, "orange", (-23.5, -15.25*sens, 19.42*sens), v22(2),
               (2*sens, -3*sens, -1))
        collision(doigt, (3, 3*sens, 0), (36, 6, 28))
        collision(doigt, (-23.5, -15.25*sens, 19.42*sens), (6.5, 81.5, 8.85))

    ET.indent(robot)
    sortie = dossier / "chariot.urdf"
    ET.ElementTree(robot).write(sortie, encoding="utf-8", xml_declaration=True)
    return sortie
