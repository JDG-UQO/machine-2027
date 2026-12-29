"""Vérifie le mappage T8L adapté au chariot simplifié.

    python -m unittest
"""

import math
import unittest

from commande import ARRET, BRAS, CONDUITE, Commande, Voie, charger_config
from identifier_canaux import plage

CONFIG = charger_config()
DT = 0.02  # la période de 20 ms du PDF
HAUT, BAS, CENTRE = 2011, 988, 1500


class Radio:
    """Une radio imaginaire : on pousse les manches par leur nom."""

    def __init__(self):
        self.carte = {nom: Voie(canal) for canal, nom in enumerate(CONFIG["radio"], 1)}
        self.canaux = [CENTRE] * 16
        self.commande = Commande(CONFIG, self.carte)
        self.mettre(SA=BAS, SD=BAS, SE=BAS, SC=CENTRE, S1=HAUT, SB=HAUT)  # Arrêt
        self.tenir(0.1)

    def mettre(self, **valeurs):
        for nom, us in valeurs.items():
            self.canaux[self.carte[nom].canal - 1] = us

    def pousser(self, nom, course):
        self.mettre(**{nom: CENTRE + course * (511 if course > 0 else 512)})

    def tenir(self, duree, signal=True):
        for _ in range(round(duree / DT)):
            consigne = self.commande.avancer(self.canaux if signal else None, DT)
        return consigne

    def mode(self, us):
        self.mettre(SB=us)
        return self.tenir(0.3)


def degres(consigne, j):
    return math.degrees(consigne.positions[j])


class Modes(unittest.TestCase):
    def test_positions_de_sb(self):
        r = Radio()
        self.assertEqual(r.mode(BAS).mode, CONDUITE)
        self.assertEqual(r.mode(CENTRE).mode, BRAS)
        self.assertEqual(r.mode(HAUT).mode, ARRET)

    def test_neutre_obligatoire(self):
        r = Radio()
        r.mode(BAS)
        r.pousser("droit_vertical", 1)
        self.assertAlmostEqual(r.tenir(1).vx, 0.8, places=3)
        avant = r.mode(CENTRE).positions["levage"]
        self.assertEqual(r.tenir(1).positions["levage"], avant)  # manche encore poussé
        r.pousser("droit_vertical", 0)
        r.tenir(0.1)
        r.pousser("droit_vertical", -1)
        self.assertLess(r.tenir(1).positions["levage"], avant - 0.08)

    def test_signal_perdu(self):
        r = Radio()
        r.mode(BAS)
        r.pousser("droit_vertical", 1)
        r.tenir(1)
        c = r.tenir(0.3, signal=False)
        self.assertEqual((c.mode, c.vx), (ARRET, 0))
        self.assertEqual(r.tenir(1).vx, 0)  # signal revenu, manche encore poussé
        r.pousser("droit_vertical", 0)
        r.tenir(0.1)
        r.pousser("droit_vertical", 1)
        self.assertAlmostEqual(r.tenir(1).vx, 0.8, places=3)

    def test_sens_de_la_base(self):
        r = Radio()
        r.mode(BAS)
        r.pousser("droit_horizontal", 1)
        r.pousser("gauche_horizontal", 1)
        c = r.tenir(1)
        self.assertLess(c.wz, 0)  # à droite = sens horaire
        self.assertLess(c.vy, 0)  # à droite


class Chariot(unittest.TestCase):
    def test_axes_independants_et_butees(self):
        r = Radio()
        c = r.mode(CENTRE)
        r.pousser("droit_horizontal", 1)
        self.assertEqual(r.tenir(1).positions, c.positions)
        r.pousser("gauche_horizontal", 1)
        d = r.tenir(0.5)
        self.assertGreater(d.positions["sortie"], 0)
        self.assertEqual(d.positions["levage"], c.positions["levage"])
        for sens, z, x in [(1, 0.2, 0.08), (-1, 0, 0)]:
            r.pousser("droit_vertical", sens)
            r.pousser("gauche_horizontal", sens)
            d = r.tenir(3)
            self.assertEqual(d.positions, dict(levage=z, sortie=x, poignet=0))
            self.assertEqual((d.vx, d.vy, d.wz), (0, 0, 0))

    def test_zone_morte_et_rampe(self):
        r = Radio()
        initial = r.mode(CENTRE)
        r.pousser("droit_vertical", 0.07)
        self.assertEqual(r.tenir(1).positions, initial.positions)
        r.pousser("droit_vertical", 1)
        self.assertAlmostEqual(r.tenir(0.1).vitesses["levage"], 0.05)
        r.tenir(0.4)
        r.pousser("droit_vertical", 0)
        self.assertAlmostEqual(r.tenir(0.3).positions["levage"], 0.15)

    def test_perte_en_mouvement(self):
        r = Radio()
        r.mode(CENTRE)
        r.mettre(gauche_horizontal=HAUT, SA=HAUT, SC=HAUT)
        r.tenir(0.3)
        stop = r.tenir(0.3, signal=False)
        apres = r.tenir(1, signal=False)
        self.assertEqual(apres.positions, stop.positions)
        self.assertEqual(apres.ouverture_mm, stop.ouverture_mm)
        r.mettre(SA=BAS)
        self.assertEqual(r.tenir(1).positions, stop.positions)

    def test_molette_chariot(self):
        r = Radio()
        r.mode(CENTRE)
        r.mettre(S1=BAS, droit_vertical=HAUT, gauche_horizontal=HAUT)
        c = r.tenir(0.5)
        self.assertAlmostEqual(c.vitesses["levage"], 0.020)
        self.assertAlmostEqual(c.vitesses["sortie"], 0.012)

    def test_molette_au_minimum(self):
        r = Radio()
        r.mettre(S1=BAS)
        r.mode(BAS)
        r.pousser("droit_vertical", 1)
        self.assertAlmostEqual(r.tenir(1).vx, 0.16, places=3)


class Boutons(unittest.TestCase):
    def test_tableau_de_la_pince(self):
        for duree, attendu in ((0.1, 1), (0.3, 3), (0.8, 15.5), (1.5, 43.5), (2.0, 63.5), (3.0, 92)):
            with self.subTest(duree=duree):
                r = Radio()
                r.mode(BAS)
                r.mettre(SA=HAUT)
                self.assertAlmostEqual(r.tenir(duree).ouverture_mm - 3, attendu, delta=0.4)

    def test_roulis_seulement_au_changement(self):
        r = Radio()
        r.mettre(SC=HAUT)  # déplacé pendant l'arrêt : ignoré
        r.tenir(0.1)
        self.assertEqual(degres(r.mode(BAS), "poignet"), 0)
        r.mettre(SC=CENTRE)
        r.tenir(0.5)
        r.mettre(SC=BAS)
        self.assertAlmostEqual(degres(r.tenir(1.5), "poignet"), -90, places=3)

    def test_transport(self):
        r = Radio()
        r.commande.positions.update(levage=0, sortie=0.08, poignet=0.5)
        r.commande.ouverture = 49
        r.mode(CENTRE)
        r.mettre(SE=HAUT)
        self.assertTrue(r.tenir(0.5).transport)
        c = r.tenir(4)
        self.assertFalse(c.transport)
        self.assertEqual(c.positions, dict(levage=0.1, sortie=0, poignet=0.5))
        self.assertEqual(c.ouverture_mm, 49)

    def test_pince_butees_et_arret(self):
        r = Radio()
        r.mode(CENTRE)
        r.mettre(SA=HAUT)
        self.assertEqual(r.tenir(4).ouverture_mm, 95)
        r.mettre(SA=BAS, SD=HAUT, SB=HAUT)
        self.assertEqual(r.tenir(1).ouverture_mm, 95)
        r.mettre(SB=BAS)
        self.assertEqual(r.tenir(4).ouverture_mm, 3)

    def test_transport_annule_par_un_manche(self):
        r = Radio()
        r.commande.positions.update(levage=0, sortie=0.08, poignet=0.5)
        r.commande.ouverture = 49
        r.mode(CENTRE)
        r.mettre(SE=HAUT)
        r.tenir(0.5)
        r.pousser("gauche_horizontal", 0.5)
        self.assertFalse(r.tenir(0.1).transport)
        r.pousser("gauche_horizontal", 0)
        arret = r.tenir(0.5).positions["levage"]
        self.assertEqual(r.tenir(1).positions["levage"], arret)

    def test_canal_inverse(self):
        voie = Voie(1, mini=HAUT, centre=CENTRE, maxi=BAS)
        self.assertAlmostEqual(voie.axe([BAS]), 1)
        self.assertAlmostEqual(voie.axe([HAUT]), -1)
        self.assertEqual(voie.position([HAUT]), 0)

    def test_identification_avec_interrupteur_au_milieu(self):
        for depart in (999, 1500, 2000):  # peu importe où SB était au départ
            sb = Voie(7, **plage("SB", depart, 999))
            self.assertEqual([sb.position([0] * 6 + [us]) for us in (2000, 1500, 999)], [0, 1, 2])


if __name__ == "__main__":
    unittest.main()
