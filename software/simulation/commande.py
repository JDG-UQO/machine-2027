"""Mappage de la radio : canaux reçus -> consignes de la base et du bras.

Deux profils de pilotage commutables à la volée (F1 dans le simulateur) :
- Mode Christ (par défaut) : SE = 0 Roues / SE = 1 Bras, S1 = pince,
  Roues : Droit Y avance, Droit X transiter, Gauche X tourner ;
  Bras  : Gauche Y élévateur, Droit Y extension.
  Un seul mouvement des roues à la fois, comme dans software/test/roue/roue.ino.
- Mode Toni (commandes d'origine) : SB = Conduite / Bras / Arrêt, S1 = vitesse 20–100 %,
  SA/SD = pince, SE = pose de transport, SC = poignet ;
  Conduite : Droit Y avance, Droit X tourner, Gauche X transiter ;
  Bras     : Droit Y élévateur, Gauche X sortie.

Aucun lien avec Genesis ni avec la carte : la même logique pourra être portée telle quelle
sur le microcontrôleur du robot.
"""

import json
import math
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

ICI = Path(__file__).parent

CONDUITE, BRAS, ARRET = "CONDUITE", "BRAS", "ARRET"
MODES_TONI = (CONDUITE, BRAS, ARRET)  # positions 1, 2 et 3 de SB en Mode Toni
CHRIST, TONI = "CHRIST", "TONI"
PROFILS = (CHRIST, TONI)
NOMS_PROFILS = {CHRIST: "Mode Christ", TONI: "Mode Toni"}
ARTICULATIONS = ("levage", "sortie", "poignet")
AXES = ("droit_vertical", "droit_horizontal", "gauche_horizontal", "gauche_vertical")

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
    profil: str = CHRIST
    signal: bool = False
    neutre_attendu: bool = True
    transport: bool = False
    molette: float = 1.0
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
    def __init__(self, config, carte, profil=CHRIST):
        manches, chariot, pince, base = (config[c] for c in ("manches", "chariot", "pince", "base"))
        self.carte = carte
        self.profil = profil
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
        self.cibles = {}  # mouvements « en position » en cours : SC (poignet) et SE (transport en Mode Toni)

        self.pince = pince
        self.ouverture = pince["ouverture_mm"][0]
        self.appui = 0.0  # durée d'appui sur SA (ouvrir) ou SD (fermer) en Mode Toni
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

    def definir_profil(self, profil):
        """Bascule entre Mode Christ et Mode Toni sans à-coup."""
        if profil not in PROFILS:
            raise ValueError(f"Profil inconnu : {profil}")
        if profil != self.profil:
            self.profil = profil
            self.neutre_attendu = True
            self.cibles.clear()
            self.en_transport = False
            self.sc = self.se = None
            self.appui = 0.0
            self.sens_pince = 0

    def avancer(self, canaux, dt):
        """Avance de `dt` secondes. `canaux` : 16 valeurs en µs, ou None sans signal."""
        signal = canaux is not None
        if not signal:
            mode = ARRET
        elif self.profil == TONI:
            mode = MODES_TONI[self.carte["SB"].position(canaux)]
        else:
            mode = BRAS if self.carte["SE"].actif(canaux) else CONDUITE

        if mode != self.mode:
            self.mode = mode
            self.neutre_attendu = True
            self.cibles.clear()  # règle 1 : tout ralentit, le bras garde sa position
            self.en_transport = False

        axes = dict.fromkeys(AXES, 0.0)
        molette = self.molette_min if self.profil == TONI else 1.0
        if signal:
            axes = {a: self._vitesse_manche(self.carte[a].axe(canaux)) for a in AXES}
            if self.profil == TONI:
                molette += (1 - self.molette_min) * self.carte["S1"].course(canaux)
            # En Mode Christ, le manche gauche vertical ne sert pas aux roues : sa position ne compte pas.
            ignore = "gauche_vertical" if self.profil == CHRIST and mode == CONDUITE else None
            if not any(v for a, v in axes.items() if a != ignore):
                self.neutre_attendu = False  # règle 2
            if self.neutre_attendu or mode == ARRET:
                axes = dict.fromkeys(AXES, 0.0)
            self._interrupteurs(canaux, mode)
        else:
            self.sc = self.se = None

        self._avancer_base(axes, molette, dt)
        self._avancer_bras(axes, molette, dt)
        if self.profil == TONI:
            self._avancer_pince_toni(canaux if mode != ARRET else None, dt)
        else:
            self._avancer_pince_christ(canaux if mode == BRAS else None, dt)
        return Consigne(
            mode=mode, profil=self.profil, signal=signal, neutre_attendu=self.neutre_attendu,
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
        """SC (poignet) et, en Mode Toni, SE (transport) agissent au changement d'état."""
        sc = self.carte["SC"].position(canaux)
        se = self.carte["SE"].actif(canaux)
        if mode != ARRET:
            if self.sc is not None and sc != self.sc:
                self.cibles["poignet"] = math.radians((-90, 0, 90)[sc])
            if self.profil == TONI and self.se is not None and se != self.se:
                self.cibles.update(self.transport)
                self.en_transport = True
        self.sc, self.se = sc, se

    def _avancer_base(self, axes, molette, dt):
        voulu = (0.0, 0.0, 0.0)
        if self.mode == CONDUITE:
            if self.profil == TONI:
                voulu = (axes["droit_vertical"], -axes["gauche_horizontal"], -axes["droit_horizontal"])
            else:
                voulu = self._un_seul_mouvement(
                    axes["droit_vertical"], -axes["droit_horizontal"], -axes["gauche_horizontal"])
        for i, maxi in enumerate(self.base_max):
            self.base[i] = _vers(self.base[i], voulu[i] * molette * maxi, maxi * dt / self.rampe)

    def _un_seul_mouvement(self, avance, lateral, rotation):
        """Garde le manche le plus poussé, comme appliquerCommandeRoues() dans roue.ino.

        STEP est commun aux quatre roues du robot : il ne peut pas combiner deux mouvements.
        À égalité, avancer passe avant glisser, et glisser avant tourner.
        """
        if abs(rotation) > max(abs(avance), abs(lateral)):
            choix = 2
        else:
            choix = 0 if abs(avance) >= abs(lateral) else 1
        if any(v for i, v in enumerate(self.base) if i != choix):
            return 0.0, 0.0, 0.0  # le mouvement précédent doit d'abord s'arrêter
        return tuple(v if i == choix else 0.0 for i, v in enumerate((avance, lateral, rotation)))

    def _avancer_bras(self, axes, molette, dt):
        voulu = dict.fromkeys(ARTICULATIONS, 0.0)
        if self.mode == BRAS:
            if self.profil == TONI:
                voulu["levage"] = axes["droit_vertical"]
                voulu["sortie"] = axes["gauche_horizontal"]
            else:
                voulu["levage"] = axes["gauche_vertical"]
                voulu["sortie"] = axes["droit_vertical"]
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

    def _avancer_pince_christ(self, canaux, dt):
        """Mode Christ : S1 (molette) règle directement l'ouverture de la pince en mode Bras."""
        if canaux is None:
            return
        bas, haut = self.pince["ouverture_mm"]
        cible = bas + self.carte["S1"].course(canaux) * (haut - bas)
        self.ouverture = _vers(self.ouverture, cible, self.pince["vitesse_rapide_mm_s"] * dt)

    def _avancer_pince_toni(self, canaux, dt):
        """Mode Toni : SA (ouvrir) / SD (fermer), appui bref lent puis accélération."""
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
