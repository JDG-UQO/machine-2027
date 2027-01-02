"""Vérifie le mappage RadioMaster T8L (SE = 0 Roues, SE = 1 Bras, S1 = pince).

    python -m unittest
"""

import math
import unittest

from commande import ARRET, BRAS, CHRIST, CONDUITE, TONI, Commande, Voie, charger_config
from identifier_canaux import plage

CONFIG = charger_config()
DT = 0.02
HAUT, BAS, CENTRE = 2011, 988, 1500


class Radio:
    """Une radio imaginaire : on pousse les manches par leur nom."""

    def __init__(self):
        self.carte = {nom: Voie(canal) for canal, nom in enumerate(CONFIG["radio"], 1)}
        self.canaux = [CENTRE] * 16
        self.commande = Commande(CONFIG, self.carte)
        self.mettre(SE=BAS, SC=CENTRE, S1=BAS)  # Mode Roues, pince fermée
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
        self.mettre(SE=us)
        return self.tenir(0.3)


def degres(consigne, j):
    return math.degrees(consigne.positions[j])


class Modes(unittest.TestCase):
    def test_positions_de_se(self):
        r = Radio()
        self.assertEqual(r.mode(BAS).mode, CONDUITE)
        self.assertEqual(r.mode(HAUT).mode, BRAS)

    def test_neutre_obligatoire(self):
        r = Radio()
        r.mode(BAS)
        r.pousser("droit_vertical", 1)
        self.assertAlmostEqual(r.tenir(1).vx, 0.8, places=3)
        avant = r.mode(HAUT).positions["sortie"]
        self.assertEqual(r.tenir(1).positions["sortie"], avant)  # manche encore poussé
        r.pousser("droit_vertical", 0)
        r.tenir(0.1)
        r.pousser("droit_vertical", 1)
        self.assertGreater(r.tenir(1).positions["sortie"], avant + 0.04)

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
        r.pousser("droit_horizontal", 1)   # transiter à droite -> vy < 0
        self.assertLess(r.tenir(1).vy, 0)
        r.pousser("droit_horizontal", 0)
        r.pousser("gauche_horizontal", 1)  # tourner à droite -> wz < 0
        self.assertLess(r.tenir(1).wz, 0)

    def test_un_seul_mouvement_a_la_fois(self):
        """Mêmes priorités que appliquerCommandeRoues() dans software/test/roue/roue.ino."""
        for avance, lateral, rotation, attendu in [
                (1, 0.5, 0.5, "vx"), (0.5, 1, 0.5, "vy"), (0.5, 0.5, 1, "wz"),
                (1, 1, 1, "vx"), (1, 0, 1, "vx"), (0, 1, 1, "vy"), (-1, 0.5, 0, "vx")]:
            r = Radio()
            r.mode(BAS)
            r.pousser("droit_vertical", avance)
            r.pousser("droit_horizontal", lateral)
            r.pousser("gauche_horizontal", rotation)
            c = r.tenir(1)
            self.assertEqual([a for a in ("vx", "vy", "wz") if getattr(c, a)], [attendu])

    def test_changement_de_mouvement_sans_melange(self):
        r = Radio()
        r.mode(BAS)
        r.pousser("droit_vertical", 1)
        r.tenir(1)
        r.pousser("droit_vertical", 0)
        r.pousser("gauche_horizontal", 1)
        for _ in range(50):
            c = r.tenir(DT)
            self.assertLessEqual(sum(v != 0 for v in (c.vx, c.vy, c.wz)), 1)
        self.assertLess(c.wz, 0)

    def test_manche_gauche_vertical_ignore_en_mode_roues(self):
        r = Radio()
        r.pousser("gauche_vertical", -1)
        r.mode(HAUT)
        self.assertTrue(r.tenir(0.1).neutre_attendu)  # il commande l'élévateur en mode Bras
        self.assertFalse(r.mode(BAS).neutre_attendu)
        r.pousser("droit_vertical", 1)
        self.assertAlmostEqual(r.tenir(1).vx, 0.8, places=3)


class Chariot(unittest.TestCase):
    def test_axes_independants_et_butees(self):
        r = Radio()
        c = r.mode(HAUT)
        r.pousser("droit_horizontal", 1)  # axe X non modélisé : rien ne bouge
        self.assertEqual(r.tenir(1).positions, c.positions)
        r.pousser("droit_vertical", 1)    # extension
        d = r.tenir(0.5)
        self.assertGreater(d.positions["sortie"], 0)
        self.assertEqual(d.positions["levage"], c.positions["levage"])
        for sens, z, x in [(1, 0.2, 0.08), (-1, 0, 0)]:
            r.pousser("gauche_vertical", sens)
            r.pousser("droit_vertical", sens)
            d = r.tenir(3)
            self.assertEqual(d.positions, dict(levage=z, sortie=x, poignet=0))
            self.assertEqual((d.vx, d.vy, d.wz), (0, 0, 0))

    def test_zone_morte_et_rampe(self):
        r = Radio()
        initial = r.mode(HAUT)
        r.pousser("gauche_vertical", 0.07)
        self.assertEqual(r.tenir(1).positions, initial.positions)
        r.pousser("gauche_vertical", 1)
        self.assertAlmostEqual(r.tenir(0.1).vitesses["levage"], 0.05)
        r.tenir(0.4)
        r.pousser("gauche_vertical", 0)
        self.assertAlmostEqual(r.tenir(0.3).positions["levage"], 0.15)

    def test_perte_en_mouvement(self):
        r = Radio()
        r.mode(HAUT)
        r.mettre(droit_vertical=HAUT, S1=HAUT, SC=HAUT)
        r.tenir(0.3)
        stop = r.tenir(0.3, signal=False)
        apres = r.tenir(1, signal=False)
        self.assertEqual(apres.positions, stop.positions)
        self.assertEqual(apres.ouverture_mm, stop.ouverture_mm)
        r.mettre(S1=BAS)
        self.assertEqual(r.tenir(1).positions, stop.positions)

    def test_pince_s1_en_mode_bras(self):
        r = Radio()
        r.mode(HAUT)
        r.mettre(S1=HAUT)
        self.assertAlmostEqual(r.tenir(3).ouverture_mm, 95, places=1)
        r.mettre(S1=BAS)
        self.assertAlmostEqual(r.tenir(3).ouverture_mm, 3, places=1)

    def test_pince_maintenue_en_mode_roues(self):
        r = Radio()
        r.mode(HAUT)
        r.mettre(S1=HAUT)
        ouverte = r.tenir(3).ouverture_mm
        r.mode(BAS)
        r.mettre(S1=BAS)
        self.assertAlmostEqual(r.tenir(2).ouverture_mm, ouverte, places=1)


class Boutons(unittest.TestCase):
    def test_roulis_seulement_au_changement(self):
        r = Radio()
        r.mettre(SC=HAUT)
        r.tenir(0.1)
        r.mettre(SC=CENTRE)
        r.tenir(0.5)
        r.mettre(SC=BAS)
        self.assertAlmostEqual(degres(r.tenir(1.5), "poignet"), -90, places=3)

    def test_canal_inverse(self):
        voie = Voie(1, mini=HAUT, centre=CENTRE, maxi=BAS)
        self.assertAlmostEqual(voie.axe([BAS]), 1)
        self.assertAlmostEqual(voie.axe([HAUT]), -1)
        self.assertEqual(voie.position([HAUT]), 0)

    def test_identification_avec_interrupteur_au_milieu(self):
        for depart in (999, 1500, 2000):
            sb = Voie(7, **plage("SB", depart, 999))
            self.assertEqual([sb.position([0] * 6 + [us]) for us in (2000, 1500, 999)], [0, 1, 2])


class ProfilToni(unittest.TestCase):
    def test_bascule_christ_vers_toni(self):
        r = Radio()
        self.assertEqual(r.mode(BAS).profil, CHRIST)
        r.commande.definir_profil(TONI)
        r.mettre(SB=BAS, S1=HAUT, SA=BAS, SD=BAS, SE=BAS)
        c = r.tenir(0.2)
        self.assertEqual((c.profil, c.mode), (TONI, CONDUITE))
        r.pousser("droit_horizontal", 1)   # Mode Toni : tourner à droite -> wz < 0
        r.pousser("gauche_horizontal", 1)  # Mode Toni : glisser à droite -> vy < 0
        c = r.tenir(1)
        self.assertLess(c.wz, 0)
        self.assertLess(c.vy, 0)

    def test_toni_bras_pince_et_transport(self):
        r = Radio()
        r.commande.definir_profil(TONI)
        r.mettre(SB=CENTRE, S1=HAUT, SA=BAS, SD=BAS, SE=BAS)
        r.tenir(0.2)
        r.pousser("droit_vertical", 1)
        r.pousser("gauche_horizontal", 1)
        r.mettre(SA=HAUT)
        c = r.tenir(1)
        self.assertGreater(c.positions["levage"], 0.14)
        self.assertGreater(c.positions["sortie"], 0.04)
        self.assertGreater(c.ouverture_mm, 20)
        r.pousser("droit_vertical", 0)
        r.pousser("gauche_horizontal", 0)
        r.mettre(SA=BAS, SE=HAUT)
        self.assertTrue(r.tenir(0.2).transport)


if __name__ == "__main__":
    unittest.main()
