"""Assemble la base et le chariot. Les roues suivent le déplacement du châssis.
Les deux pignons, la manivelle et la tringle suivent les déplacements linéaires par des
consignes couplées : leurs dents et leurs axes ne transmettent pas d'effort.
"""

import math
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from chariot import POIGNET_Z, bielle
from rendu import habiller

ICI = Path(__file__).parent
BASE_PROVISOIRE = ICI / "urdf/base_roulante.urdf"

# Gains et inerties provisoires en unités SI (N/m ou N·m/rad).
ACTIONNEURS = {
    "levage": (12000.0, 135.0, 0.20),
    "sortie": (5000.0, 60.0, 0.10),
    "poignet": (4.0, 0.12, 0.0008),
    "pignon_levage": (20.0, 0.6, 0.004),
    "pignon_pince": (3.0, 0.08, 0.0005),
    "machoire_gauche": (5000.0, 47.0, 0.10),
    "machoire_droite": (5000.0, 47.0, 0.10),
    "manivelle": (8.0, 0.10, 0.0005),
    "tringle": (8.0, 0.10, 0.0005),
}
# Base : raideur, amortissement et force maximale. 20 N correspond à peu près à
# l'adhérence d'un robot de 3,2 kg. La raideur retient la base quand le bras bouge.
BASE = {"base_x": (2000.0, 160.0, 20.0), "base_y": (2000.0, 160.0, 20.0), "base_lacet": (40.0, 2.2, 2.5)}
ROUE_KV, ROUE_COUPLE = 0.02, 1.0


def fichier_base(config):
    """URDF de la base choisie dans config.toml ; la base provisoire est refaite au besoin."""
    fichier, generateur = ICI / config["base"]["urdf"], ICI / "urdf/generer_base.py"
    if fichier == BASE_PROVISOIRE and not (
            fichier.exists() and fichier.stat().st_mtime > generateur.stat().st_mtime):
        subprocess.run([sys.executable, str(generateur)], check=True)
    return fichier


def assembler(fichier_base, support_bras, fichier_bras, sortie):
    base, bras = ET.parse(fichier_base).getroot(), ET.parse(fichier_bras).getroot()
    robot = ET.Element("robot", name="robot_complet")
    robot.append(ET.Comment(" Genere par robot.py a chaque lancement : ne pas modifier. "))

    for nom in ("monde", "glissiere_x", "glissiere_y"):
        lien = ET.SubElement(robot, "link", name=nom)
        if nom != "monde":
            inertie = ET.SubElement(lien, "inertial")
            ET.SubElement(inertie, "mass", value="0.01")
            ET.SubElement(inertie, "inertia", ixx="1e-5", ixy="0", ixz="0", iyy="1e-5", iyz="0", izz="1e-5")
    robot.extend([*base, *bras])

    enfants = {j.find("child").get("link") for j in base.iter("joint")}
    chassis = next(l.get("name") for l in base.iter("link") if l.get("name") not in enfants)
    for nom, genre, parent, enfant, axe in (
        ("base_x", "prismatic", "monde", "glissiere_x", "1 0 0"),
        ("base_y", "prismatic", "glissiere_x", "glissiere_y", "0 1 0"),
        ("base_lacet", "continuous", "glissiere_y", chassis, "0 0 1"),
        ("bras_sur_base", "fixed", support_bras, "mat", None),
    ):
        joint = ET.SubElement(robot, "joint", name=nom, type=genre)
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=enfant)
        if axe:
            ET.SubElement(joint, "axis", xyz=axe)
            bornes = {"lower": "-50", "upper": "50"} if genre == "prismatic" else {}
            ET.SubElement(joint, "limit", **bornes, effort="50", velocity="10")
    habiller(robot, Path(sortie).parent / "meshes_rendu")
    ET.indent(robot)
    ET.ElementTree(robot).write(sortie, encoding="utf-8", xml_declaration=True)
    return sortie


def hauteur_basse_mm(config):
    """Hauteur de l'axe de la pince au-dessus du plancher, levage en butée basse."""
    base = config["base"]
    for joint in ET.parse(fichier_base(config)).iter("joint"):
        if joint.find("child").get("link") == base["support_bras"]:
            return 1000 * float(joint.find("origin").get("xyz").split()[2]) + POIGNET_Z
    raise ValueError(f"{base['urdf']} : aucun joint ne porte {base['support_bras']}")


def positions_chariot(consigne, config, sortie=None):
    """Coordonnées Genesis dans l'ordre des ACTIONNEURS, en mètres et radians.

    `sortie` : position mesurée, que la tringle suit si la pince est retenue par un obstacle.
    """
    p = consigne.positions
    pince = config["pince"]
    levage = p["levage"] * 1000 / config["chariot"]["rayon_levage_mm"]
    serrage = (consigne.ouverture_mm - pince["ouverture_mm"][0]) / (2 * pince["rayon_pignon_mm"])
    demi = consigne.ouverture_mm / 2000
    tringlerie = bielle(1000 * (p["sortie"] if sortie is None else sortie))
    return [p["levage"], p["sortie"], p["poignet"], levage, serrage, demi, demi, *tringlerie]


class Robot:
    """Relie les consignes de commande.py aux articulations de l'entité Genesis."""

    def __init__(self, entite, config, pose):
        self.entite = entite
        self.config = config
        self.pose = pose  # x (m), y (m), lacet (rad) de départ
        base = config["base"]
        self.noms = [*BASE, *ACTIONNEURS, *base["roues"].values()]
        self.ddl = [entite.get_joint(n).dofs_idx_local[0] for n in self.noms]
        self.reperes = [entite.get_link(n).idx_local for n in ("chariot", "doigt_gauche", "doigt_droite")]
        self.rayon_roue = base["roue_diametre_m"] / 2
        self.roues = self._cinematique(base)

        n, nb, ns = len(self.noms), len(BASE), len(ACTIONNEURS)
        kp, kv, force = np.zeros(n), np.full(n, ROUE_KV), np.full(n, ROUE_COUPLE)
        kp[:nb], kv[:nb], force[:nb] = zip(*BASE.values())
        self.retard_max = force[:nb] / kp[:nb]
        kp[nb:nb + ns], kv[nb:nb + ns], inertie = zip(*ACTIONNEURS.values())
        force[nb:nb + ns] = entite.get_dofs_force_range(self.ddl[nb:nb + ns])[1].cpu().numpy()
        entite.set_dofs_kp(kp, self.ddl)  # 0 pour les roues : vitesse seule
        entite.set_dofs_kv(kv, self.ddl)
        entite.set_dofs_force_range(-force, force, self.ddl)
        entite.set_dofs_armature(np.array(inertie), self.ddl[nb:nb + ns])

    def _cinematique(self, base):
        """Matrice (vx, vy, wz) -> vitesse de chaque roue, d'après sa place dans l'URDF."""
        lignes, self.places_roues = [], []
        for place, joint in base["roues"].items():
            x, y, _ = np.asarray(self.entite.get_joint(joint).pos, dtype=float)
            self.places_roues.append((x, y))
            if base["type"] == "mecanum":
                sens = -1 if place in ("avant_gauche", "arriere_droite") else 1
                lignes.append((1, sens, sens * x - y))
            else:
                lignes.append((1, 0, -y))
        return np.array(lignes) / self.rayon_roue

    def _positions(self, consigne, sortie=None):
        return positions_chariot(consigne, self.config, sortie)

    def placer(self, consigne):
        """Met le robot d'un coup dans la pose de départ."""
        self.cible = np.array(self.pose)
        self.entite.set_dofs_position([*self.pose, *self._positions(consigne), 0, 0, 0, 0], self.ddl)

    def etat(self):
        """Positions mesurées : dictionnaire nom d'articulation -> valeur (m ou rad)."""
        q = self.entite.get_dofs_position(self.ddl).cpu().numpy()
        return dict(zip(self.noms, q.tolist()))

    def points(self, etat):
        """Base, lacet, chariot et pince dans le monde, pour la caméra."""
        chariot, gauche, droite = self.entite.get_links_pos(self.reperes).cpu().numpy().reshape(3, 3)
        return (etat["base_x"], etat["base_y"]), etat["base_lacet"], chariot, (gauche + droite) / 2

    def roues_au_sol(self, etat):
        """Point de contact (x, y) des quatre roues."""
        c, s = math.cos(etat["base_lacet"]), math.sin(etat["base_lacet"])
        return [(etat["base_x"] + c * x - s * y, etat["base_y"] + s * x + c * y) for x, y in self.places_roues]

    def appliquer(self, consigne, etat, dt):
        c, s = math.cos(self.cible[2]), math.sin(self.cible[2])
        vitesses = [c * consigne.vx - s * consigne.vy, s * consigne.vx + c * consigne.vy, consigne.wz]
        # La cible avance avec la commande, mais jamais plus loin que ce que la force permet
        # de rattraper : bloquée par un mur, la base repart dès qu'on inverse le manche.
        mesure = np.array([etat[j] for j in BASE])
        self.cible = np.clip(self.cible + np.array(vitesses) * dt, mesure - self.retard_max, mesure + self.retard_max)
        v = consigne.vitesses
        vitesses += [v["levage"], v["sortie"], v["poignet"],
                     v["levage"] * 1000 / self.config["chariot"]["rayon_levage_mm"], 0, 0, 0, 0, 0]
        vitesses += (self.roues @ (consigne.vx, consigne.vy, consigne.wz)).tolist()
        positions = self.cible.tolist() + self._positions(consigne, etat["sortie"]) + [0.0] * 4
        self.entite.control_dofs_position_velocity(positions, vitesses, self.ddl)
