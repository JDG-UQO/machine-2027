"""Ce qu'on voit : les panneaux d'état et la caméra qui suit le robot.

En mode CONDUITE la caméra cadre large, du côté de la zone de pilotage. En mode BRAS elle
se rapproche et cadre le chariot, la pince et la charge, de trois quarts avant.
"""

import math

import numpy as np
import pyglet
from genesis.vis.viewer_plugins import ViewerPlugin

from commande import ARRET, BRAS, CONDUITE, NOMS_PROFILS

COULEURS = {CONDUITE: (72, 165, 255), BRAS: (255, 158, 52), ARRET: (236, 78, 70)}
BLANC, GRIS, PANNEAU = (240, 243, 247, 255), (158, 168, 180, 255), (16, 19, 24)
POLICE = ("Ubuntu Sans", "Ubuntu", "Segoe UI", "Helvetica Neue", "DejaVu Sans")
AIDE = "Échap : reset   ·   F1 : Christ/Toni   ·   F2 : ESP32/Mega   ·   Z : vue   ·   F11 : plein écran"


class Camera(ViewerPlugin):
    """Orbite lissée autour du robot. La souris règle la vue du mode en cours, qui la garde.

    gauche : tourner    droite ou milieu : déplacer    molette : zoom    Z : vue d'origine
    """

    SUIVI, TRANSITION = 0.12, 0.40  # constantes de temps, en secondes

    def __init__(self, section):
        super().__init__()
        cote = 1 if section == 1 else -1  # le pilote est du côté extérieur de sa section
        # azimut, élévation (rad), distance (m), puis décalage de la cible (m).
        self.origine = {CONDUITE: (math.radians(180 - 38 * cote), math.radians(50), 1.75, np.array((0.22, -0.16 * cote, 0.0))),
                        BRAS: (None, math.radians(30), None, np.zeros(3))}
        self.vues = dict(self.origine)
        self.mode, self.etat, self.cible = CONDUITE, None, None
        self.lacet, self.angle_bras = 0.0, None  # angle choisi à la souris, mesuré depuis le robot

    def suivre(self, mode, base, lacet, chariot, pince, dt):
        """Une image : `base`, `chariot` et `pince` sont des points du monde, en mètres."""
        if mode != ARRET and mode != self.mode:  # à l'arrêt, on garde la dernière vue
            self.mode = mode
            azimut = None if self.angle_bras is None else lacet + self.angle_bras
            self.vues[BRAS] = (azimut, *self.vues[BRAS][1:])
        self.lacet = lacet
        azimut, elevation, distance, decalage = self.vues[self.mode]
        if self.mode == BRAS:
            cible = 0.32 * chariot + 0.68 * pince
            if azimut is None:
                # De trois quarts avant, pour voir la charge entre les mâchoires, du côté le plus proche.
                actuel = self.etat[0] if self.etat is not None else self.origine[CONDUITE][0]
                azimut = min((lacet + s * math.radians(65) for s in (1, -1)),
                             key=lambda a: abs(math.remainder(a - actuel, math.tau)))
                self.vues[BRAS] = (azimut, elevation, distance, decalage)
            if distance is None:  # le cadre suit la sortie de la pince
                distance = 0.25 + 0.74 * float(np.linalg.norm(pince - chariot))
        else:
            cible = np.array((base[0], base[1], 0.08))
        cible = cible + decalage

        if self.etat is None:
            self.etat, self.cible = np.array((azimut, elevation, math.log(distance))), cible
        ecart = np.array((math.remainder(azimut - self.etat[0], math.tau), elevation - self.etat[1],
                          math.log(distance) - self.etat[2]))
        self.etat = self.etat + ecart * (1 - math.exp(-dt / self.TRANSITION))
        # La cible rattrape vite le robot, plus doucement quand elle change de sujet.
        loin = min(1.0, float(np.linalg.norm(cible - self.cible)) / 0.15)
        tau = self.SUIVI + loin * (self.TRANSITION - self.SUIVI)
        self.cible = self.cible + (cible - self.cible) * (1 - math.exp(-dt / tau))
        self._placer()

    def _placer(self):
        a, e, d = self.etat[0], self.etat[1], math.exp(self.etat[2])
        arriere = np.array((math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)))
        droite = np.array((-math.sin(a), math.cos(a), 0.0))
        pose = np.eye(4)
        pose[:3, 0], pose[:3, 1], pose[:3, 2] = droite, np.cross(arriere, droite), arriere
        pose[:3, 3] = self.cible + d * arriere
        self.viewer.trackball.set_camera_pose(pose, self.cible)

    def _regler(self, d_azimut=0.0, d_elevation=0.0, zoom=1.0, decalage=0.0):
        if self.etat is None:
            return
        _, _, distance, ancien = self.vues[self.mode]
        a = self.etat[0] + d_azimut
        e = min(max(self.etat[1] + d_elevation, math.radians(2)), math.radians(88))
        if zoom != 1.0:
            distance = min(max((distance or math.exp(self.etat[2])) * zoom, 0.15), 6.0)
        self.etat = np.array((a, e, self.etat[2]))
        self.vues[self.mode] = (a, e, distance, ancien + decalage)
        if self.mode == BRAS and d_azimut:
            self.angle_bras = a - self.lacet

    def on_mouse_drag(self, x, y, dx, dy, boutons, touches):
        if boutons & pyglet.window.mouse.LEFT:
            self._regler(-0.005 * dx, -0.005 * dy)
        elif self.etat is not None:
            pose, pas = self.viewer.trackball.pose, 0.0011 * math.exp(self.etat[2])
            self._regler(decalage=-pas * (dx * pose[:3, 0] + dy * pose[:3, 1]))

    def on_mouse_scroll(self, x, y, dx, dy):
        self._regler(zoom=0.9 ** dy)

    def on_key_press(self, touche, touches):
        if touche == pyglet.window.key.Z:
            self.vues, self.angle_bras = dict(self.origine), None


class Tableau(ViewerPlugin):
    """Panneaux d'état dessinés par-dessus l'image."""

    PERIODE = 8  # images entre deux mises à jour du texte

    def __init__(self, hauteur_basse_mm):
        self.hauteur_basse_mm = hauteur_basse_mm
        super().__init__()
        self.lot = None
        self.compteur = 0

    def _creer(self):
        self.lot = pyglet.graphics.Batch()
        fond, texte = (pyglet.graphics.Group(order=o) for o in (0, 1))
        forme = lambda *a, **k: pyglet.shapes.RoundedRectangle(*a, **k, batch=self.lot, group=fond)
        self.panneaux = [forme(0, 0, 10, 10, 10, color=(*PANNEAU, 205)) for _ in range(4)]
        self.voyant = pyglet.shapes.Circle(0, 0, 7, batch=self.lot, group=texte)

        def etiquette(taille, couleur=BLANC, gras=False, ancre="left"):
            return pyglet.text.Label("", font_name=POLICE, font_size=taille, weight="bold" if gras else "normal",
                                     color=couleur, anchor_x=ancre, anchor_y="center", batch=self.lot, group=texte)
        self.mode, self.radio = etiquette(18, gras=True), etiquette(11, GRIS)
        self.noms = [etiquette(10, GRIS, ancre="center") for _ in range(8)]
        self.valeurs = [etiquette(14, gras=True, ancre="center") for _ in range(8)]
        self.message = etiquette(16, gras=True, ancre="center")
        self.aide = [etiquette(10, GRIS, ancre="right") for _ in range(4)]

    def montrer(self, consigne, liaison, etat, images_s, message):
        """Prépare le texte ; le dessin se fait dans on_draw."""
        self.compteur += 1
        if self.lot is not None and self.compteur % self.PERIODE:
            return
        trame, radio = liaison.derniere, liaison.etat()
        if trame is not None and trame.lq > 0:
            radio += f"   ·   qualité {trame.lq} %   ·   {trame.rssi} dBm"
        aide = getattr(liaison, "aide", lambda mode: [])(consigne.mode)
        degres = lambda v: f"{round(math.degrees(v)) + 0:+d}°"
        profil = NOMS_PROFILS.get(consigne.profil, consigne.profil)
        self.contenu = dict(
            mode=f"{consigne.mode}   ·   {profil}" + ("   ·   transport" if consigne.transport else ""),
            couleur=COULEURS[consigne.mode],
            radio=f"{liaison.nom} : {radio}   ·   {images_s:.0f} images/s", message=message, aide=[*aide, AIDE],
            cases=[("Avance", f"{consigne.vx + 0:+.2f} m/s"), ("Latéral", f"{consigne.vy + 0:+.2f} m/s"),
                   ("Rotation", f"{degres(consigne.wz)}/s"), ("Vitesse", f"{consigne.molette:.0%}"),
                   ("Hauteur", f"{self.hauteur_basse_mm + 1000 * etat['levage']:.0f} mm"),
                   ("Sortie", f"{round(1000 * etat['sortie']) + 0} mm"),
                   ("Poignet", degres(etat["poignet"])),
                   ("Pince", f"{1000 * (etat['machoire_gauche'] + etat['machoire_droite']):.0f} mm")])
        if self.lot is None:
            self._creer()
        self._disposer()

    def _disposer(self):
        c, (l, h) = self.contenu, self.viewer.get_size()

        def ecrire(etiquette, texte, x, y, couleur=None):
            if etiquette.text != texte:
                etiquette.text = texte
            if couleur and tuple(etiquette.color) != couleur:
                etiquette.color = couleur
            if (etiquette.x, etiquette.y) != (x, y):
                etiquette.position = (x, y, 0)

        def cadre(panneau, x, y, largeur, hauteur):
            panneau.position, panneau.width, panneau.height = (x, y), largeur, hauteur

        ecrire(self.mode, c["mode"], 52, h - 40, (*c["couleur"], 255))
        ecrire(self.radio, c["radio"], 32, h - 68)
        self.voyant.position, self.voyant.color = (39, h - 40), (*c["couleur"], 255)
        cadre(self.panneaux[0], 16, h - 86, max(self.radio.content_width, self.mode.content_width + 20) + 34, 70)

        pas = [98] * 4 + [100] * 4
        x = gauche = (l - sum(pas)) // 2
        for (nom, valeur), etiquette, chiffre, largeur in zip(c["cases"], self.noms, self.valeurs, pas):
            ecrire(etiquette, nom, x + largeur // 2, 60)
            ecrire(chiffre, valeur, x + largeur // 2, 37)
            x += largeur
        cadre(self.panneaux[1], gauche - 12, 18, sum(pas) + 24, 58)

        ecrire(self.message, c["message"], l // 2, h - 42, (*c["couleur"], 255))
        cadre(self.panneaux[2], l // 2 - self.message.content_width // 2 - 20, h - 62,
              self.message.content_width + 40, 40)
        self.panneaux[2].visible = bool(c["message"])
        lignes = c["aide"] + [""] * (len(self.aide) - len(c["aide"]))
        for i, (etiquette, texte) in enumerate(zip(self.aide, lignes)):
            ecrire(etiquette, texte, l - 32, h - 34 - 20 * i)
        largeur = max(e.content_width for e in self.aide)
        bas = h - 52 - 20 * (len(c["aide"]) - 1)
        cadre(self.panneaux[3], l - 48 - largeur, bas, largeur + 32, h - 16 - bas)

    def on_draw(self):
        if self.lot is None:
            return
        gl, fenetre = pyglet.gl, self.viewer
        l, h = fenetre.get_size()
        gl.glViewport(0, 0, *fenetre.get_framebuffer_size())
        gl.glDisable(gl.GL_DEPTH_TEST)
        gl.glDisable(gl.GL_CULL_FACE)
        fenetre.projection = pyglet.math.Mat4.orthogonal_projection(0, l, 0, h, -1, 1)
        fenetre.view = pyglet.math.Mat4()
        self.lot.draw()
        gl.glEnable(gl.GL_DEPTH_TEST)
