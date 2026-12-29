"""Vérifie la disposition de terrain.toml et la règle de la rivière.

    python -m unittest
"""

import math
import sys
import tomllib
import unittest

import numpy as np
from scipy import ndimage, signal

import terrain

sys.path.insert(0, str(terrain.ICI / "urdf"))
import generer_terrain as g  # noqa: E402


def stations():
    """Coins (x, y) en pouces, vus de dessus, de chaque pièce posée sur le plancher."""
    plan = tomllib.loads(g.DISPOSITION.read_text(encoding="utf-8"))
    g.matieres()
    d = g.Dessin()
    poses = [("machine à papier", g.machine_a_papier, plan["machine_a_papier"]), ("four", g.four, plan["four"]),
             ("mélangeur", g.melangeur, plan["melangeur"]), ("imprimante", g.imprimante, plan["imprimante"])]
    poses += [(f"distributeur {i}", g.distributeur, r) for i, r in enumerate(plan["distributeur"], 1)]
    poses += [(f"étagère {i}", g.etagere, r) for i, r in enumerate(plan["etagere"], 1)]
    for nom, dessiner, reglage in poses:
        debut = len(d.collisions)
        dessiner(d, **reglage)
        for pose, taille in d.collisions[debut:]:
            coins = np.array(((-1, -1), (1, -1), (1, 1), (-1, 1))) * taille[:2] / 2
            yield nom, coins @ pose[:2, :2].T + pose[:2, 3]


# Où le robot doit se présenter, dans le repère de la station (façade vers les -x).
ACCES = {
    "machine_a_papier": {"ballots": (0, 0), "rouleau": (0, -21.6)},
    "four": {"sortie": (-4.5, 0)},
    "melangeur": {"cônes": (-3.5, -7.4), "boules": (-3.5, 0), "demi-cylindres": (-3.5, 7.4),
                  "poches": (6.8, 2.8), "cartouches": (7.5, -2.4)},
    "imprimante": {"sortie": (-2.95, 4.0), "cartouches": (0, -2.15), "rouleau": (5.0, -1.7)},
    "distributeur": {"plateau": (-4.06, 0)},
}


def acces():
    """Points d'accès (nom, x, y) sur le terrain, en pouces."""
    plan = tomllib.loads(g.DISPOSITION.read_text(encoding="utf-8"))
    for station, points in ACCES.items():
        reglages = plan[station] if isinstance(plan[station], list) else [plan[station]]
        for i, r in enumerate(reglages, 1):
            a = math.radians(r.get("angle", 0))
            for nom, (px, py) in points.items():
                yield (f"{station} {i} : {nom}", r["x"] + px * math.cos(a) - py * math.sin(a),
                       -r["y"] + px * math.sin(a) + py * math.cos(a))


def atteignables(cote, y0, depart, pas=0.2):
    """Positions du centre qu'un robot carré de `cote` po, qui tourne sur place, atteint depuis `depart`."""
    n, m = round(g.LONG / pas), round(g.LARGE / pas)
    x, y = np.meshgrid((np.arange(n) + 0.5) * pas, y0 + (np.arange(m) + 0.5) * pas, indexing="ij")
    occupe = np.zeros((n, m), bool)
    for _, coins in stations():
        cotes = np.roll(coins, -1, 0) - coins
        sens = np.sign(cotes[0, 0] * cotes[1, 1] - cotes[0, 1] * cotes[1, 0])
        occupe |= np.logical_and.reduce([sens * (u * (y - b) - v * (x - a)) >= 0 for (u, v), (a, b) in zip(cotes, coins)])
    marge = math.ceil(cote / pas)
    occupe = np.pad(occupe, marge, constant_values=True)
    k = np.arange(-marge, marge + 1) * pas
    u, v = np.meshgrid(k, k, indexing="ij")
    libre = []
    for a in np.radians(np.arange(0, 90, 7.5)):
        forme = np.maximum(np.abs(u * np.cos(a) + v * np.sin(a)), np.abs(v * np.cos(a) - u * np.sin(a))) <= cote / 2 - pas / 2
        libre.append(signal.fftconvolve(occupe, forme, "same") < 0.5)
    libre = np.array(libre + libre[:1])  # un quart de tour redonne le même carré
    zones, _ = ndimage.label(libre)
    i, j = (round(c / pas) + marge for c in (depart[0], depart[1] - y0))
    ids = set(zones[:, i, j]) - {0}
    while True:
        ici = np.isin(zones, list(ids))
        plus = ids | (set(zones[-1][ici[0]]) | set(zones[0][ici[-1]])) - {0}
        if plus == ids:
            break
        ids = plus
    i, j = np.nonzero(ici.any(0))
    return np.column_stack(((i - marge + 0.5) * pas, y0 + (j - marge + 0.5) * pas))


class Terrain(unittest.TestCase):
    def test_stations_accessibles_a_un_robot_de_un_pied(self):
        """Page 8 du cahier : chaque station est accessible à un robot de 1 x 1 x 1 pi."""
        fond = -(2 * g.LARGE + g.RIVIERE)
        for y0, depart in ((-g.LARGE, (6.3, -6.3)), (fond, (6.3, fond + 6.3))):
            centres = atteignables(12, y0, depart)
            for nom, x, y in acces():
                if y0 - 1 <= y <= y0 + g.LARGE + 5:
                    with self.subTest(nom):
                        ecart = np.hypot(*(centres - (x, y)).T).min() - 6
                        self.assertLess(ecart, 3.0, f"{nom} : le robot reste à {ecart:.1f} po")

    def test_stations_sur_le_terrain(self):
        for nom, coins in stations():
            with self.subTest(nom):
                self.assertTrue(np.all((coins[:, 0] >= 0) & (coins[:, 0] <= g.LONG)), f"{nom} sort en x")
                self.assertTrue(np.all((coins[:, 1] <= 0) & (coins[:, 1] >= -(2 * g.LARGE + g.RIVIERE))), f"{nom} sort en y")

    def test_zones_de_depart_libres(self):
        for nom, coins in stations():
            for y in (0, -(2 * g.LARGE + g.RIVIERE)):
                distance = np.hypot(coins[:, 0], coins[:, 1] - y).min()
                self.assertGreater(distance, g.DEPART, f"{nom} empiète sur une zone de départ")

    def test_la_base_seule_tient_dans_le_quart_de_cercle(self):
        for section, coin in ((1, 0.0), (2, -(2 * terrain.LARGE + terrain.RIVIERE))):
            x, y, _ = terrain.depart(section)
            loin = math.hypot(x + 0.105, abs(y - coin) + 0.1075)
            self.assertLess(loin, 12 * terrain.PO)

    def test_riviere(self):
        bord = -48 * terrain.PO
        self.assertFalse(terrain.dans_la_riviere([(1.0, bord + 0.01)]))
        self.assertTrue(terrain.dans_la_riviere([(1.0, bord + 0.01), (1.0, bord - 0.01)]))
        self.assertFalse(terrain.dans_la_riviere([(1.0, -61 * terrain.PO)]))

    def test_plaques_decoupees(self):
        m = g.extruder(((0, 0), (21.5, 0), (21.5, 2.25), (18, 2.25), (18, 12), (0, 12)), 0, 0.25)
        m.merge_vertices()
        self.assertTrue(m.is_watertight)
        self.assertAlmostEqual(m.volume, (18 * 12 + 3.5 * 2.25) * 0.25)


if __name__ == "__main__":
    unittest.main()
