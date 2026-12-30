"""Essais physiques sur la disposition de référence, sans radio ni fenêtre.

    python essai_genesis.py 1    # butées et étagère
    python essai_genesis.py 2    # prise du rouleau au sol
"""
import argparse
import tomllib

import numpy as np

import terrain
from commande import TONI, charger_config
from simuler import Simulation


def essai(section):
    config = charger_config()
    sim = Simulation(config, fenetre=False, section=section, profil=TONI)
    canaux = [1500] * 16

    def tenir(secondes, **commandes):
        # Repartir du neutre pour les commandes momentanées.
        valeurs = dict(SA="mini", SD="mini", SC="centre", SB="centre", S1="maxi", SE="mini",
                       droit_vertical="centre", droit_horizontal="centre", gauche_horizontal="centre")
        valeurs.update(commandes)
        for nom, position in valeurs.items():
            voie = sim.carte[nom]
            canaux[voie.canal - 1] = getattr(voie, position)
        for _ in range(round(secondes / sim.image)):
            sim.avancer(canaux)
        assert not sim.noye
        return sim.robot.etat()

    def preparer(x, y, levage, ouverture):
        sim.robot.pose = (x, y, 0)
        sim.recommencer()
        sim.commande.positions["levage"] = levage
        sim.commande.ouverture = ouverture
        sim.robot.placer(sim.commande.avancer(None, sim.dt))

    # Du centre de la base au centre d'un ballot tenu, pince sortie : le ballot est 7 mm
    # devant le milieu des doigts.
    base, _, _, doigts = sim.robot.points(sim.robot.etat())
    portee = float(np.hypot(*(doigts[:2] - base))) + config["chariot"]["course_sortie_mm"] / 1000 + 0.007
    print(f"Portée devant le centre de la base : {portee*1000:.0f} mm")

    if section == 2:
        # Rouleau libre sur le plancher, axe parallèle à l'avance du chariot.
        preparer(0.62, -1.90, 0.012, 95)
        rouleau = sim.ressources[-1]
        rouleau.set_pos(np.array([0.626 + portee, -1.90, 0.042]))
        rouleau.set_quat(np.sqrt(0.5) * np.array([1., 0., 1., 0.]))
        tenir(0.3)
        tenir(1.6, gauche_horizontal="maxi")
        z = float(rouleau.get_pos()[2])
        assert abs(z - 0.041275) < 0.001
        tenir(0.79, SD="maxi")
        tenir(0.3)
        tenir(0.6, droit_vertical="maxi")
        tenir(0.5)
        gain = float(rouleau.get_pos()[2]) - z
        print(f"Levée du rouleau par son diamètre : {gain*1000:.1f} mm")
        assert gain > 0.055
        return

    tenir(0.2)
    haut = tenir(3.2, droit_vertical="maxi", gauche_horizontal="maxi", SA="maxi")
    assert abs(haut["levage"] - 0.200) < 0.001
    assert abs(haut["sortie"] - 0.080) < 0.001
    assert abs(haut["machoire_gauche"] + haut["machoire_droite"] - 0.095) < 0.001
    bas = tenir(2.6, droit_vertical="mini", gauche_horizontal="maxi")
    assert abs(bas["levage"]) < 0.001
    print(f"Course de levage mesurée : {(haut['levage'] - bas['levage'])*1000:.1f} mm")

    etagere = tomllib.loads(terrain.DISPOSITION.read_text(encoding="utf-8"))["etagere"][0]
    assert etagere["angle"] == 0, "L'essai suppose une approche en +x."
    x, y = etagere["x"] * terrain.PO, -etagere["y"] * terrain.PO
    for niveau, surface in enumerate((0.251, 3.999, 8.0), 1):
        z = (surface + 1) * terrain.PO
        preparer(x - portee, y, z + 0.0005 - sim.hauteur_basse_mm/1000, 61)
        ballot = sim.ressources[0]
        ballot.set_pos(np.array([x, y, z + 0.0005]))
        ballot.set_quat(np.array([1., 0., 0., 0.]))
        tenir(0.25)
        etat = tenir(1.65, gauche_horizontal="maxi")
        centre = sim.robot.points(etat)[-1]
        assert np.linalg.norm(centre - [x - 0.007, y, z]) < 0.001
        tenir(0.71, SD="maxi")
        tenir(0.15)
        depart = ballot.get_pos().cpu().numpy().copy()
        tenir(0.20, droit_vertical="maxi")
        tenir(0.4)
        gain = float(ballot.get_pos()[2]) - depart[2]
        print(f"Niveau {niveau} · hauteur {centre[2]*1000:.1f} mm · levée du ballot {gain*1000:.1f} mm")
        # En haut, la course de levage est épuisée : le ballot sort en glissant sur la tablette.
        assert gain > (0.018 if niveau < 3 else -0.001)
        tenir(1.6, gauche_horizontal="mini")
        fin = ballot.get_pos().cpu().numpy()
        print(f"          ballot retiré de {(depart[0] - fin[0])*1000:.0f} mm")
        assert depart[0] - fin[0] > 0.075 and fin[2] - depart[2] > (0.018 if niveau < 3 else -0.002)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("section", type=int, choices=(1, 2))
    essai(parser.parse_args().section)
