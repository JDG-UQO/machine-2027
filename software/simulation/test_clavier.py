"""Vérifie que le clavier donne les mêmes commandes que la radio.

    python -m unittest
"""

import math
import unittest

from pyglet.window import key

from clavier import Clavier
from commande import ARRET, BRAS, CONDUITE, TONI, Commande, Voie, charger_config

DT = 1 / 120


class Touches(unittest.TestCase):
    def setUp(self):
        self.config = charger_config()
        self.clavier = Clavier({nom: Voie(**v) for nom, v in self.config["radio"].items()}, self.config)
        self.commande = Commande(self.config, self.clavier.carte)
        self.tenir(0.1)

    def tenir(self, duree, *touches):
        for t in touches:
            self.clavier.on_key_press(t, 0)
        for _ in range(round(duree / DT)):
            consigne = self.commande.avancer(self.clavier.canaux(), DT)
        for t in touches:
            self.clavier.on_key_release(t, 0)
        return consigne

    def test_depart_en_conduite(self):
        c = self.tenir(0.1)
        self.assertEqual((c.mode, c.signal, c.molette), (CONDUITE, True, 1.0))

    def test_modes(self):
        for touche, mode in ((key._2, BRAS), (key._1, CONDUITE), (key.TAB, BRAS), (key.TAB, CONDUITE), (key.NUM_2, BRAS)):
            self.tenir(0.05, touche)
            self.assertEqual(self.tenir(0.1).mode, mode)

    def test_conduite(self):
        for touche, axe, signe in ((key.UP, "vx", 1), (key.DOWN, "vx", -1), (key.LEFT, "vy", 1),
                                   (key.RIGHT, "vy", -1), (key.A, "wz", 1), (key.D, "wz", -1)):
            c = self.tenir(0.5, touche)
            self.assertGreater(signe * getattr(c, axe), 0.1, (touche, axe))
            c = self.tenir(0.5)
            self.assertAlmostEqual(getattr(c, axe), 0)

    def test_touches_opposees(self):
        self.assertAlmostEqual(self.tenir(0.5, key.UP, key.DOWN).vx, 0)

    def test_bras(self):
        self.tenir(0.3, key._2)
        self.assertGreater(self.tenir(1, key.W).positions["levage"], 0.03)
        self.assertGreater(self.tenir(1, key.UP).positions["sortie"], 0.02)
        self.assertAlmostEqual(self.tenir(3, key.DOWN).positions["sortie"], 0)
        c = self.tenir(4, key.S)
        self.assertAlmostEqual(c.positions["levage"], 0)
        self.assertEqual((c.vx, c.vy, c.wz), (0, 0, 0))

    def test_pince_et_poignet(self):
        self.tenir(0.3, key._2)
        ouverte = self.tenir(1.5, key.O).ouverture_mm
        self.assertGreater(ouverte, 20)
        self.assertAlmostEqual(self.tenir(0.5).ouverture_mm, ouverte, delta=1)
        self.assertLess(self.tenir(1.0, key.F).ouverture_mm, ouverte)
        self.tenir(0.05, key.E)
        self.assertAlmostEqual(math.degrees(self.tenir(2).positions["poignet"]), 90, delta=0.5)
        self.tenir(0.05, key.Q)
        self.tenir(0.05, key.Q)
        self.assertAlmostEqual(math.degrees(self.tenir(3).positions["poignet"]), -90, delta=0.5)

    def test_fenetre_quittee(self):
        recus = {}

        class Fenetre:
            def push_handlers(self, **evenements):
                recus.update(evenements)

        self.clavier.build(Fenetre(), None, None)
        self.clavier.on_key_press(key.UP, 0)
        recus["on_deactivate"]()
        self.assertAlmostEqual(self.tenir(0.5).vx, 0)


    def test_bascule_mode_toni(self):
        self.commande.definir_profil(TONI)
        self.clavier.definir_profil(TONI)
        self.tenir(0.1)
        self.assertGreater(self.tenir(0.5, key.LEFT).wz, 0.1)
        self.assertGreater(self.tenir(0.5, key.A).vy, 0.1)
        self.tenir(0.05, key._3)
        self.assertEqual(self.tenir(0.1).mode, ARRET)
        self.tenir(0.05, key._2)
        self.assertEqual(self.tenir(0.1).mode, BRAS)
        self.assertGreater(self.tenir(1.0, key.O).ouverture_mm, 15)


if __name__ == "__main__":
    unittest.main()
