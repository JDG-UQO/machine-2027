"""Contrôles du modèle, sans fenêtre ni moteur physique.

    python -m unittest
"""

import math
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from chariot import MANIVELLE, TRINGLE, bielle, generer
from commande import Commande, charger_carte, charger_config
from emetteur_test import Demo
from robot import ACTIONNEURS, fichier_base, hauteur_basse_mm, positions_chariot


class Modele(unittest.TestCase):
    def setUp(self):
        self.config = charger_config()
        self.carte = charger_carte(self.config)
        self.commande = Commande(self.config, self.carte)

    def test_courses_et_engrenages(self):
        with tempfile.TemporaryDirectory() as dossier:
            arbre = ET.parse(generer(self.config, Path(dossier)))
            for mesh in arbre.iter("mesh"):
                self.assertTrue((Path(dossier) / mesh.get("filename")).is_file())
        joints = {j.get("name"): j for j in arbre.iter("joint")}
        self.assertEqual(set(joints), set(ACTIONNEURS))
        for levage, sortie, ouverture in [(0, 0, 3), (0.1, 0.04, 49), (0.2, 0.08, 95)]:
            c = self.commande.avancer(None, 0.02)
            c.positions.update(levage=levage, sortie=sortie)
            c.ouverture_mm = ouverture
            q = dict(zip(ACTIONNEURS, positions_chariot(c, self.config), strict=True))
            self.assertAlmostEqual(q["pignon_levage"] * 0.044, levage)
            self.assertAlmostEqual(q["pignon_pince"] * 32 + 3, ouverture)
            self.assertAlmostEqual(q["machoire_gauche"], ouverture / 2000)
            self.assertEqual(q["machoire_gauche"], q["machoire_droite"])
            for nom, position in q.items():
                limite = joints[nom].find("limit")
                self.assertTrue(float(limite.get("lower")) <= position <= float(limite.get("upper")))
        self.assertAlmostEqual(math.degrees(q["pignon_pince"]), 164.7, delta=0.1)
        self.assertLess(math.degrees(q["pignon_levage"]), 270)

    def test_course_irrealisable(self):
        self.config["chariot"]["course_levage_mm"] = 210
        with self.assertRaises(ValueError):
            generer(self.config)

    def test_tringle(self):
        """La manivelle et la tringle rejoignent le berceau sur toute la course."""
        for sortie in range(0, 81, 5):
            manivelle, tringle = bielle(sortie)
            x = MANIVELLE * math.cos(manivelle) + TRINGLE * math.cos(manivelle + tringle)
            z = MANIVELLE * math.sin(manivelle) + TRINGLE * math.sin(manivelle + tringle)
            self.assertAlmostEqual(abs(x), 30 + sortie, places=6)
            self.assertAlmostEqual(z, 0, places=6)

    def test_gabarit_de_hauteur(self):
        """Mât et bras NFC (304 mm) sous 12 po, pince assez basse pour le plancher."""
        base = ET.parse(fichier_base(self.config))
        pied = next(j for j in base.iter("joint") if j.find("child").get("link") == "support_bras")
        z = 1000 * float(pied.find("origin").get("xyz").split()[2])
        self.assertLessEqual(z + 304, 304.8 + 1e-6)
        self.assertLess(hauteur_basse_mm(self.config), 31.8)  # centre d'un ballot posé au sol

    def test_ouvertures_utiles(self):
        mini, maxi = self.config["pince"]["ouverture_mm"]
        for objet in (5, 6, 50.8, 60.3, 82.6):
            self.assertLess(mini, objet)
            self.assertGreater(maxi, objet)

    def test_demo_canaux_mesures(self):
        demo = Demo(self.carte, 0.02)
        valeurs = [self.commande.avancer(demo.canaux(), 0.02) for _ in range(750)]
        self.assertEqual({c.mode for c in valeurs}, {"CONDUITE", "BRAS", "ARRET"})
        self.assertTrue(any(c.transport for c in valeurs))
        self.assertTrue(any(not c.signal for c in valeurs))
        self.assertAlmostEqual(max(c.positions["sortie"] for c in valeurs), 0.08)
        self.assertGreater(max(c.positions["levage"] for c in valeurs), 0.16)
        self.assertEqual(max(c.ouverture_mm for c in valeurs), 95)
        self.assertAlmostEqual(valeurs[-1].positions["levage"], 0.1)
        self.assertEqual(valeurs[-1].positions["sortie"], 0)


if __name__ == "__main__":
    unittest.main()
