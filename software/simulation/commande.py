"""Mappage de la radio : canaux reçus -> consignes de la base et du bras.

Mappage de la RadioMaster T8L (voir docs/commande_conduite.jpg et docs/commande_bras.jpg).
Aucun lien avec Genesis ni avec la carte : la même logique pourra être portée telle quelle
sur le microcontrôleur du robot.

    commande = Commande(config, carte)
    consigne = commande.avancer(canaux_us, dt)   # canaux_us = None : signal perdu
"""

import json
import math
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

ICI = Path(__file__).parent

CONDUITE, BRAS, ARRET = "CONDUITE", "BRAS", "ARRET"
MODES = (CONDUITE, BRAS, ARRET)  # positions 1, 2 et 3 de SB
ARTICULATIONS = ("levage", "sortie", "poignet")
AXES = ("droit_vertical", "droit_horizontal", "gauche_horizontal")

US_MIN, US_CENTRE, US_MAX = 988, 1500, 2011


@dataclass
class Voie:
    """Une commande de la radio et la plage mesurée de son canal, en microsecondes.

    `mini` est la valeur au repos, à gauche, en bas ou en position 1 ; `maxi` est à
    l'autre bout. mini > maxi décrit donc un canal inversé.
    """

    canal: int
    mini: float = US_MIN
    centre: float = US_CENTRE
    maxi: float = US_MAX

    def axe(self, canaux):
        """De -1 à +1, 0 au centre."""
        us = canaux[self.canal - 1]
        bout = self.maxi if (us - self.centre) * (self.maxi - self.centre) > 0 else self.mini
        signe = 1 if bout == self.maxi else -1
        return signe * min(1.0, (us - self.centre) / (bout - self.centre))

    def course(self, canaux):
        """De 0 à 1, d'un bout à l'autre."""
        us = canaux[self.canal - 1]
        return min(1.0, max(0.0, (us - self.mini) / (self.maxi - self.mini)))

    def position(self, canaux):
        """0, 1 ou 2 pour un interrupteur à trois positions."""
        return min(2, int(self.course(canaux) * 3))

    def actif(self, canaux):
        return self.course(canaux) > 0.5


def charger_config():
    return tomllib.loads((ICI / "config.toml").read_text(encoding="utf-8"))


def charger_carte(config):
    """Canal de chaque commande : canaux.json s'il existe, sinon config.toml."""
    mesures = ICI / "canaux.json"
    voies = json.loads(mesures.read_text(encoding="utf-8")) if mesures.exists() else config["radio"]
    return {nom: Voie(**voie) for nom, voie in voies.items()}


@dataclass
class Consigne:
    mode: str = ARRET
    signal: bool = False
    neutre_attendu: bool = True
    transport: bool = False
    molette: float = 0.2
    # Base, dans son propre repère : avance (m/s), latéral vers la gauche (m/s),
    # rotation antihoraire (rad/s).
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    # Levage et sortie en m, poignet en rad, vitesses par seconde.
    positions: dict = field(default_factory=dict)
    vitesses: dict = field(default_factory=dict)
    ouverture_mm: float = 3.0


def _vers(valeur, cible, pas):
    """Rapproche `valeur` de `cible` d'au plus `pas`."""
    return min(cible, valeur + pas) if cible > valeur else max(cible, valeur - pas)


class Commande:
    def __init__(self, config, carte):
        manches, chariot, pince, base = (config[c] for c in ("manches", "chariot", "pince", "base"))
        self.carte = carte
        self.zone_morte = manches["zone_morte"]
        self.rampe = manches["rampe_s"]
        self.molette_min = manches["molette_min"]

        self.vmax = {
            "levage": chariot["vitesse_levage_mm_s"] / 1000,
            "sortie": chariot["vitesse_sortie_mm_s"] / 1000,
            "poignet": math.radians(chariot["vitesse_poignet_deg_s"]),
        }
        hauteur = chariot["course_levage_mm"] / 1000
        self.butees = {"levage": (0, hauteur), "sortie": (0, chariot["course_sortie_mm"] / 1000),
                       "poignet": (-math.pi / 2, math.pi / 2)}
        self.transport = {"levage": hauteur / 2, "sortie": 0.0}
        self.positions = dict(self.transport, poignet=0.0)
        self.vitesses = dict.fromkeys(ARTICULATIONS, 0.0)
        self.cibles = {}  # mouvements « en position » en cours : SC (poignet) et SE

        self.pince = pince
        self.ouverture = pince["ouverture_mm"][0]
        self.appui = 0.0  # durée d'appui sur SA (ouvrir) ou SD (fermer)
        self.sens_pince = 0

        self.base_max = (
            base["vitesse_max_m_s"],
            base["vitesse_laterale_max_m_s"] if base["type"] == "mecanum" else 0.0,
            math.radians(base["rotation_max_deg_s"]),
        )
        self.base = [0.0, 0.0, 0.0]

        self.mode = ARRET
        self.neutre_attendu = True
        self.en_transport = False
        self.sc = self.se = None  # None : position à lire sans rien déplacer

    def avancer(self, canaux, dt):
        """Avance de `dt` secondes. `canaux` : 16 valeurs en µs, ou None sans signal."""
        signal = canaux is not None
        mode = MODES[self.carte["SB"].position(canaux)] if signal else ARRET
        if mode != self.mode:
            self.mode = mode
            self.neutre_attendu = True
            self.cibles.clear()  # règle 1 : tout ralentit, le bras garde sa position
            self.en_transport = False

        axes = dict.fromkeys(AXES, 0.0)
        molette = self.molette_min
        if signal:
            axes = {a: self._vitesse_manche(self.carte[a].axe(canaux)) for a in AXES}
            molette += (1 - self.molette_min) * self.carte["S1"].course(canaux)
            if not any(axes.values()):
                self.neutre_attendu = False  # règle 2
            if self.neutre_attendu or mode == ARRET:
                axes = dict.fromkeys(AXES, 0.0)
            self._interrupteurs(canaux, mode)
        else:
            self.sc = self.se = None

        self._avancer_base(axes, molette, dt)
        self._avancer_bras(axes, molette, dt)
        self._avancer_pince(canaux if mode != ARRET else None, dt)
        return Consigne(
            mode=mode, signal=signal, neutre_attendu=self.neutre_attendu,
            transport=self.en_transport, molette=molette,
            vx=self.base[0], vy=self.base[1], wz=self.base[2],
            positions=dict(self.positions), vitesses=dict(self.vitesses),
            ouverture_mm=self.ouverture,
        )

    def _vitesse_manche(self, course):
        depassement = abs(course) - self.zone_morte
        if depassement <= 0:
            return 0.0
        return math.copysign(depassement / (1 - self.zone_morte), course)

    def _interrupteurs(self, canaux, mode):
        """SC et SE agissent quand ils changent, jamais selon leur état (règle 3)."""
        sc, se = self.carte["SC"].position(canaux), self.carte["SE"].actif(canaux)
        if mode != ARRET:
            if self.sc is not None and sc != self.sc:
                self.cibles["poignet"] = math.radians((-90, 0, 90)[sc])
            if self.se is not None and se != self.se:
                self.cibles.update(self.transport)
                self.en_transport = True
        self.sc, self.se = sc, se

    def _avancer_base(self, axes, molette, dt):
        voulu = (0.0, 0.0, 0.0)
        if self.mode == CONDUITE:
            # Manche à droite = à droite : négatif en x avant, y gauche, z haut.
            voulu = (axes["droit_vertical"], -axes["gauche_horizontal"], -axes["droit_horizontal"])
        for i, maxi in enumerate(self.base_max):
            self.base[i] = _vers(self.base[i], voulu[i] * molette * maxi, maxi * dt / self.rampe)

    def _avancer_bras(self, axes, molette, dt):
        voulu = dict.fromkeys(ARTICULATIONS, 0.0)
        if self.mode == BRAS:
            voulu["levage"] = axes["droit_vertical"]
            voulu["sortie"] = axes["gauche_horizontal"]
            if self.en_transport and any(voulu.values()):
                for j in self.transport:
                    self.cibles.pop(j, None)
                self.en_transport = False

        for j in ARTICULATIONS:
            acceleration = self.vmax[j] / self.rampe
            if j in self.cibles:
                ecart = self.cibles[j] - self.positions[j]
                # Vitesse d'où l'on peut encore s'arrêter pile sur la cible.
                vitesse = min(self.vmax[j], math.sqrt(2 * acceleration * abs(ecart)), abs(ecart) / dt)
                vitesse = math.copysign(vitesse, ecart)
            else:
                vitesse = voulu[j] * molette * self.vmax[j]
            self.vitesses[j] = _vers(self.vitesses[j], vitesse, acceleration * dt)

            position = self.positions[j] + self.vitesses[j] * dt
            bas, haut = self.butees[j]
            if j in self.cibles and (self.cibles[j] - position) * ecart <= 0:
                position = self.cibles.pop(j)
                self.vitesses[j] = 0.0
            if not bas <= position <= haut:
                position = min(haut, max(bas, position))
                self.vitesses[j] = 0.0
            self.positions[j] = position
        if self.en_transport and not self.cibles.keys() & self.transport.keys():
            self.en_transport = False

    def _avancer_pince(self, canaux, dt):
        """Un appui bref fait un petit pas, un appui long accélère."""
        sens = 0
        if canaux is not None:
            sens = int(self.carte["SA"].actif(canaux)) - int(self.carte["SD"].actif(canaux))
        if sens != self.sens_pince:
            self.sens_pince = sens
            self.appui = 0.0
        if sens == 0:
            return
        p = self.pince
        avancement = (self.appui - p["duree_lente_s"]) / (p["duree_rapide_s"] - p["duree_lente_s"])
        avancement = min(1.0, max(0.0, avancement))
        vitesse = p["vitesse_lente_mm_s"] + avancement * (p["vitesse_rapide_mm_s"] - p["vitesse_lente_mm_s"])
        self.appui += dt
        bas, haut = p["ouverture_mm"]
        self.ouverture = min(haut, max(bas, self.ouverture + sens * vitesse * dt))
