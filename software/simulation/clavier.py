"""Pilotage au clavier : chaque touche joue le rôle d'une commande de la radio.

Le clavier produit les mêmes canaux que la T8L. Les modes, les rampes et les sécurités de
commande.py s'appliquent donc de la même façon.
"""

from genesis.vis.keybindings import Key
from genesis.vis.viewer_plugins import ViewerPlugin

from commande import BRAS, CONDUITE

MANCHES = {
    "droit_vertical": (Key.DOWN, Key.UP),
    "droit_horizontal": (Key.LEFT, Key.RIGHT),
    "gauche_horizontal": (Key.A, Key.D),
}
BOUTONS = {"SA": Key.O, "SD": Key.F}  # actifs tant que la touche est enfoncée
MODES = {Key._1: 0.0, Key.NUM_1: 0.0, Key._2: 0.5, Key.NUM_2: 0.5, Key._3: 1.0, Key.NUM_3: 1.0}
POIGNET = {Key.Q: -0.5, Key.E: 0.5}
VITESSE = {Key.PLUS: 1, Key.EQUAL: 1, Key.NUM_ADD: 1, Key.PAGEUP: 1,
           Key.MINUS: -1, Key.NUM_SUBTRACT: -1, Key.PAGEDOWN: -1}

AIDE_MODE = {
    CONDUITE: "Flèches : avancer, reculer, tourner   ·   A D : glisser à gauche, à droite",
    BRAS: "Flèches haut et bas : monter, descendre   ·   A D : rentrer, sortir la pince",
}
AIDE = ("1 : Conduite   ·   2 : Bras   ·   3 : Arrêt",
        "O F : ouvrir, fermer la pince   ·   Q E : poignet   ·   T : transport   ·   + − : vitesse")


def bornes(voie, valeur):
    """Valeur du canal en µs pour une position de 0 (repos) à 1."""
    return voie.mini + valeur * (voie.maxi - voie.mini)


class Clavier(ViewerPlugin):
    nom = "Clavier"
    neutre = "Relâcher les touches"
    derniere = None  # pas de qualité de lien à afficher

    def __init__(self, carte, config):
        super().__init__()
        self.carte = carte
        self.pas = config["clavier"]["molette_pas"]
        self.enfoncees = set()
        # Départ en Conduite, poignet droit.
        self.positions = {"SB": 0.0, "SC": 0.5, "SE": 0.0, "S1": config["clavier"]["molette_depart"]}

    def build(self, viewer, camera, scene):
        super().build(viewer, camera, scene)
        # Une touche relâchée dans une autre fenêtre n'est jamais signalée : on lâche tout.
        viewer.push_handlers(on_deactivate=self.enfoncees.clear)

    def on_key_press(self, touche, touches):
        self.enfoncees.add(touche)
        p = self.positions
        if touche in MODES:
            p["SB"] = MODES[touche]
        elif touche in POIGNET:
            p["SC"] = min(1.0, max(0.0, p["SC"] + POIGNET[touche]))
        elif touche in VITESSE:
            p["S1"] = min(1.0, max(0.0, p["S1"] + VITESSE[touche] * self.pas))
        elif touche == Key.T:
            p["SE"] = 1.0 - p["SE"]

    def on_key_release(self, touche, touches):
        self.enfoncees.discard(touche)

    def canaux(self):
        canaux = [1500.0] * 16
        for nom, (moins, plus) in MANCHES.items():
            voie, sens = self.carte[nom], (plus in self.enfoncees) - (moins in self.enfoncees)
            canaux[voie.canal - 1] = (voie.mini, voie.centre, voie.maxi)[sens + 1]
        positions = {**self.positions, **{nom: float(t in self.enfoncees) for nom, t in BOUTONS.items()}}
        for nom, valeur in positions.items():
            canaux[self.carte[nom].canal - 1] = bornes(self.carte[nom], valeur)
        return tuple(canaux)

    def etat(self):
        return "OK"

    def aide(self, mode):
        return [AIDE[0], *([AIDE_MODE[mode]] if mode in AIDE_MODE else []), AIDE[1]]

    def fermer(self):
        pass
