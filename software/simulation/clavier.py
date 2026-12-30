"""Pilotage au clavier : chaque touche joue le rôle d'une commande de la radio.

Gère les deux profils commutables avec F1 :
- Mode Christ (par défaut)
- Mode Toni (commandes d'origine)
"""

from genesis.vis.keybindings import Key
from genesis.vis.viewer_plugins import ViewerPlugin

from commande import BRAS, CHRIST, CONDUITE, TONI

MANCHES = {
    "droit_vertical": (Key.DOWN, Key.UP),
    "droit_horizontal": (Key.LEFT, Key.RIGHT),
    "gauche_vertical": (Key.S, Key.W),
    "gauche_horizontal": (Key.A, Key.D),
}
BOUTONS_TONI = {"SA": Key.O, "SD": Key.F}
MODES_CHRIST = {Key._1: 0.0, Key.NUM_1: 0.0, Key._2: 1.0, Key.NUM_2: 1.0}
MODES_TONI = {Key._1: 0.0, Key.NUM_1: 0.0, Key._2: 0.5, Key.NUM_2: 0.5, Key._3: 1.0, Key.NUM_3: 1.0}
POIGNET = {Key.Q: -0.5, Key.E: 0.5}
VITESSE = {Key.PLUS: 1, Key.EQUAL: 1, Key.NUM_ADD: 1, Key.PAGEUP: 1,
           Key.MINUS: -1, Key.NUM_SUBTRACT: -1, Key.PAGEDOWN: -1}

AIDE_CHRIST = {
    CONDUITE: "↑↓ : avancer/reculer   ·   ←→ : transiter   ·   A D : tourner",
    BRAS: "W S : élévateur   ·   ↑↓ : extension   ·   O F : pince (S1)",
}
AIDE_TONI = {
    CONDUITE: "Flèches : avancer, reculer, tourner   ·   A D : glisser à gauche, à droite",
    BRAS: "Flèches haut et bas : monter, descendre   ·   A D : rentrer, sortir la pince",
}
ENTETE_CHRIST = ("1 : Roues (SE=0)   ·   2 : Bras (SE=1)   ·   Tab : basculer",
                 "Q E : poignet (SC)   ·   F1 : passer en Mode Toni")
ENTETE_TONI = ("1 : Conduite   ·   2 : Bras   ·   3 : Arrêt",
               "O F : pince   ·   Q E : poignet   ·   T : transport   ·   + − : vitesse   ·   F1 : Mode Christ")


def bornes(voie, valeur):
    """Valeur du canal en µs pour une position de 0 (repos) à 1."""
    return voie.mini + valeur * (voie.maxi - voie.mini)


class Clavier(ViewerPlugin):
    nom = "Clavier"
    neutre = "Relâcher les touches"
    derniere = None  # pas de qualité de lien à afficher

    def __init__(self, carte, config, profil=CHRIST):
        super().__init__()
        self.carte = carte
        self.config = config
        self.pas = config["clavier"]["molette_pas"]
        self.molette_depart = config["clavier"]["molette_depart"]
        self.ouverture_mm = config["pince"]["ouverture_mm"]
        self.enfoncees = set()
        self.profil = profil
        s1 = self.molette_depart if profil == TONI else 0.0
        self.positions = {"SB": 0.0, "SC": 0.5, "SE": 0.0, "S1": s1}

    def definir_profil(self, profil, ouverture_mm=None):
        """Adapte les positions clavier lors du passage Mode Christ <-> Mode Toni."""
        self.profil = profil
        self.enfoncees.clear()
        if profil == TONI:
            self.positions["SB"] = 0.0
            self.positions["S1"] = self.molette_depart
        else:
            self.positions["SE"] = 0.0
            if ouverture_mm is not None:
                bas, haut = self.ouverture_mm
                self.positions["S1"] = min(1.0, max(0.0, (ouverture_mm - bas) / (haut - bas)))
            else:
                self.positions["S1"] = 0.0

    def build(self, viewer, camera, scene):
        super().build(viewer, camera, scene)
        # Une touche relâchée dans une autre fenêtre n'est jamais signalée : on lâche tout.
        viewer.push_handlers(on_deactivate=self.enfoncees.clear)

    def on_key_press(self, touche, touches):
        self.enfoncees.add(touche)
        p = self.positions
        if touche in POIGNET:
            p["SC"] = min(1.0, max(0.0, p["SC"] + POIGNET[touche]))
        elif self.profil == TONI:
            if touche in MODES_TONI:
                p["SB"] = MODES_TONI[touche]
            elif touche in VITESSE:
                p["S1"] = min(1.0, max(0.0, p["S1"] + VITESSE[touche] * self.pas))
            elif touche == Key.T:
                p["SE"] = 1.0 - p["SE"]
        else:
            if touche in MODES_CHRIST:
                p["SE"] = MODES_CHRIST[touche]
            elif touche == Key.TAB:
                p["SE"] = 1.0 - p["SE"]

    def on_key_release(self, touche, touches):
        self.enfoncees.discard(touche)

    def canaux(self):
        if self.profil == CHRIST:
            # Fait évoluer la molette S1 tant que O (ouvrir) ou F (fermer) est maintenue (~39 mm/s à 120 Hz).
            sens_pince = (Key.O in self.enfoncees) - (Key.F in self.enfoncees)
            if sens_pince:
                self.positions["S1"] = min(1.0, max(0.0, self.positions["S1"] + sens_pince * 0.0035))
        canaux = [1500.0] * 16
        for nom, (moins, plus) in MANCHES.items():
            voie, sens = self.carte[nom], (plus in self.enfoncees) - (moins in self.enfoncees)
            canaux[voie.canal - 1] = (voie.mini, voie.centre, voie.maxi)[sens + 1]
        positions = dict(self.positions)
        if self.profil == TONI:
            positions.update({nom: float(t in self.enfoncees) for nom, t in BOUTONS_TONI.items()})
        for nom, valeur in positions.items():
            canaux[self.carte[nom].canal - 1] = bornes(self.carte[nom], valeur)
        return tuple(canaux)

    def etat(self):
        return "OK"

    def aide(self, mode):
        if self.profil == TONI:
            return [ENTETE_TONI[0], *([AIDE_TONI[mode]] if mode in AIDE_TONI else []), ENTETE_TONI[1]]
        return [ENTETE_CHRIST[0], *([AIDE_CHRIST[mode]] if mode in AIDE_CHRIST else []), ENTETE_CHRIST[1]]

    def fermer(self):
        pass
