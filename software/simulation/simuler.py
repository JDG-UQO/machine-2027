"""Simulateur du robot : la radio ou le clavier pilote le robot virtuel.

    python simuler.py                    carte USB si elle est branchée, sinon clavier
    python simuler.py --source clavier   clavier, demo, usb ou wifi

T8L -> récepteur ELRS -> ESP32-S3 ou Mega -> USB -> liaison.py -> commande.py -> Genesis
"""

import argparse
import time
from pathlib import Path

import genesis as gs
import pyglet
from genesis.vis.keybindings import Key, Keybind

import chariot
import terrain
from affichage import Camera, Tableau
from commande import ARRET, CHRIST, NOMS_PROFILS, TONI, Commande, charger_carte, charger_config
from clavier import Clavier
from emetteur_test import Demo
from liaison import ajouter_options, ouvrir, ports_usb
from robot import Robot, assembler, fichier_base, hauteur_basse_mm

ICI = Path(__file__).parent


def lisser_les_bords(echantillons):
    """Anticrénelage de la fenêtre : Genesis demande 2 échantillons par pixel, sans réglage."""
    originale = pyglet.gl.Config
    pyglet.gl.Config = lambda **o: originale(**{**o, **({"samples": echantillons} if "samples" in o else {})})
    return lambda: setattr(pyglet.gl, "Config", originale)


class Simulation:
    def __init__(self, config, fenetre=True, gpu=False, section=1, profil=CHRIST, comm="esp32"):
        self.config = config
        self.carte = charger_carte(config)
        self.profil = profil
        self.comm = comm
        reglages = config["simulation"]
        self.image = 1 / reglages["images_par_s"]
        self.pas = reglages["pas_par_image"]
        self.dt = self.image / self.pas

        base = config["base"]
        fichier = assembler(fichier_base(config), base["support_bras"], chariot.generer(config),
                            ICI / "urdf/robot_complet.urdf")
        # Un seul robot : le processeur va plus vite que la carte graphique, qui ne sert
        # qu'à l'affichage (voir README.md, « Fluidité »).
        gs.init(backend=gs.gpu if gpu else gs.cpu, logging_level="error")
        self.scene = gs.Scene(
            sim_options=gs.options.SimOptions(dt=self.dt, substeps=2),
            rigid_options=gs.options.RigidOptions(
                iterations=50,
                noslip_iterations=10,
                constraint_timeconst=0.008,
                enable_torsional_friction=True,
                enable_rolling_friction=True,
                box_box_detection=True,
            ),
            viewer_options=gs.options.ViewerOptions(
                res=(1600, 900), refresh_rate=reglages["images_par_s"], realtime_factor=None, run_in_thread=False,
                camera_fov=42, enable_help_text=False,
                enable_default_keybinds=False),  # ils prendraient les touches du pilotage
            vis_options=gs.options.VisOptions(**terrain.RENDU),
            show_viewer=fenetre,
        )
        self.ressources = terrain.ajouter(self.scene, section)
        entite = self.scene.add_entity(gs.morphs.URDF(file=str(fichier), fixed=True),
                                       material=gs.materials.Rigid(friction=1.0))
        self.hauteur_basse_mm = hauteur_basse_mm(config)
        self.tableau, self.camera = Tableau(self.hauteur_basse_mm), Camera(section)
        if fenetre:
            self.scene.viewer.add_plugin(self.tableau)
            self.scene.viewer.add_plugin(self.camera)
        retablir = lisser_les_bords(reglages["anticrenelage"])
        self.scene.build()
        retablir()
        self.robot = Robot(entite, config, terrain.depart(section))
        self._recommencer = False
        self._basculer_profil = False
        self._basculer_comm = False
        self.recommencer()
        if fenetre:
            self.scene.viewer.register_keybinds(
                Keybind("recommencer", Key.BACKSPACE, callback=lambda: setattr(self, "_recommencer", True)),
                Keybind("basculer_profil", Key.F1, callback=lambda: setattr(self, "_basculer_profil", True)),
                Keybind("basculer_comm", Key.F2, callback=lambda: setattr(self, "_basculer_comm", True)),
                Keybind("plein_ecran", Key.F11, callback=self._plein_ecran))
            # Intercepte Échap avant pyglet pour réinitialiser au lieu de fermer la fenêtre.
            def _intercepter_echap(symbol, modifiers):
                if symbol == pyglet.window.key.ESCAPE:
                    self._recommencer = True
                    return pyglet.event.EVENT_HANDLED
                return None
            self.camera.viewer.push_handlers(on_key_press=_intercepter_echap)

    def _plein_ecran(self):
        fenetre = self.camera.viewer
        fenetre.set_fullscreen(not fenetre.fullscreen)

    def basculer_profil(self, liaison=None):
        self.profil = TONI if self.profil == CHRIST else CHRIST
        self.commande.definir_profil(self.profil)
        if isinstance(liaison, Clavier):
            liaison.definir_profil(self.profil, self.consigne.ouverture_mm)
        print(f"Profil actif : {NOMS_PROFILS[self.profil]}", flush=True)

    def basculer_comm(self, liaison, args):
        """Bascule F2 entre réception ESP32 (paquets JDG1) et Arduino Mega (texte CRSF)."""
        self.comm = "mega" if self.comm == "esp32" else "esp32"
        liaison.fermer()
        source = "mega" if self.comm == "mega" else ("wifi" if args.source == "wifi" else "usb")
        nouvelle = ouvrir(source, args, self.config)
        self.commande.neutre_attendu = True
        print(f"Communication : {nouvelle.nom}", flush=True)
        return nouvelle

    def recommencer(self):
        self.scene.reset()
        self.commande = Commande(self.config, self.carte, profil=self.profil)
        self.consigne = self.commande.avancer(None, self.dt)
        self.robot.placer(self.consigne)
        self.etat = self.robot.etat()
        self.noye = self._recommencer = False

    def avancer(self, canaux):
        """Une image : `pas` pas de physique, sans dessiner."""
        if self._recommencer:
            self.recommencer()
        self.etat = self.robot.etat()
        # FAQ 1 : un robot qui touche la rivière ne bouge plus jusqu'à la réinitialisation.
        self.noye = self.noye or terrain.dans_la_riviere(self.robot.roues_au_sol(self.etat))
        for _ in range(self.pas):
            self.consigne = self.commande.avancer(None if self.noye else canaux, self.dt)
            self.robot.appliquer(self.consigne, self.etat, self.dt)
            self.scene.step(update_visualizer=False)
        return self.consigne

    def message(self, liaison):
        if self.noye:
            return "Dans la rivière : Retour arrière pour recommencer"
        if self.consigne.signal and self.consigne.neutre_attendu and self.consigne.mode != ARRET:
            return liaison.neutre
        return ""

    def montrer(self, liaison, images_s):
        self.tableau.montrer(self.consigne, liaison, self.etat, images_s, self.message(liaison))
        self.camera.suivre(self.consigne.mode, *self.robot.points(self.etat), self.image)
        self.scene.viewer.update(auto_refresh=True, force=True)


def choisir_source(args, config):
    """Liaison avec la carte, ou None pour le clavier et la démo."""
    if args.source in ("usb", "wifi", "mega"):
        return ouvrir(args.source, args, config)
    if args.source == "auto" and (args.port or ports_usb()):
        print("Carte USB détectée, attente de ses paquets...", flush=True)
        liaison = ouvrir("usb", args, config)
        fin = time.monotonic() + 2 * liaison.ESSAI
        while liaison.derniere is None and time.monotonic() < fin:
            time.sleep(0.05)
        if liaison.derniere is not None:
            return liaison
        print(f"Aucun paquet reçu ({liaison.etat()}) : pilotage au clavier.", flush=True)
        liaison.fermer()
    return None


def main():
    options = argparse.ArgumentParser(description="Pilote le robot virtuel avec la radio ou le clavier.")
    options.add_argument("--source", choices=("auto", "usb", "wifi", "mega", "clavier", "demo"), default="auto",
                         help="auto : carte USB si elle répond, sinon clavier ; mega : Arduino Mega texte CRSF")
    ajouter_options(options)
    options.add_argument("--gpu", action="store_true",
                         help="physique sur la carte graphique NVIDIA, AMD ou Apple (rarement plus rapide ici)")
    options.add_argument("--section", type=int, choices=(1, 2), default=1, help="section où démarre le robot")
    options.add_argument("--sans-fenetre", action="store_true")
    options.add_argument("--duree", type=float, default=float("inf"), help="secondes, puis bilan de fluidité")
    args = options.parse_args()

    if args.sans_fenetre and args.source in ("auto", "clavier"):
        options.error("--sans-fenetre demande --source demo, usb, wifi ou mega : le clavier a besoin de la fenêtre")

    config = charger_config()
    liaison = choisir_source(args, config)
    comm = "mega" if args.source == "mega" else "esp32"
    simulation = Simulation(config, fenetre=not args.sans_fenetre, gpu=args.gpu, section=args.section, comm=comm)
    if liaison is None:
        liaison = (Demo(simulation.carte, simulation.image) if args.source == "demo"
                   else Clavier(simulation.carte, config))
    viewer = simulation.scene.viewer
    if isinstance(liaison, Clavier):
        viewer.add_plugin(liaison)
    print(f"Commande : {liaison.nom}", flush=True)

    durees, calculs, mode, etat_radio, images_s = [], [], None, None, 0.0
    debut = precedente = echeance = time.perf_counter()
    try:
        while time.perf_counter() - debut < args.duree and (viewer is None or viewer.is_alive()):
            avant = time.perf_counter()
            if simulation._basculer_profil:
                simulation._basculer_profil = False
                simulation.basculer_profil(liaison)
            if simulation._basculer_comm:
                simulation._basculer_comm = False
                liaison = simulation.basculer_comm(liaison, args)
            consigne = simulation.avancer(liaison.canaux())
            if viewer is not None:
                simulation.montrer(liaison, images_s)
            if (consigne.mode, liaison.etat()) != (mode, etat_radio):
                mode, etat_radio = consigne.mode, liaison.etat()
                print(f"[{time.perf_counter() - debut:6.1f} s] {mode:8s} | {etat_radio}", flush=True)

            # Une image dure toujours le même temps simulé : on attend l'échéance, et après
            # un gros retard on repart de maintenant au lieu d'accélérer pour rattraper.
            maintenant = time.perf_counter()
            calculs.append(maintenant - avant)
            echeance += simulation.image
            if echeance < maintenant - 0.1:
                echeance = maintenant
            while (reste := echeance - time.perf_counter()) > 0:
                time.sleep(max(0.0, reste - 0.0005) if reste > 0.001 else 0)
            maintenant = time.perf_counter()
            durees.append(maintenant - precedente)
            images_s += 0.05 * (1 / durees[-1] - images_s)
            precedente = maintenant
    except KeyboardInterrupt:
        pass
    except gs.GenesisException as erreur:  # fenêtre fermée pendant une image
        if "Viewer closed" not in str(erreur):
            raise
    liaison.fermer()

    durees, calculs = sorted(durees[60:]), sorted(calculs[60:])
    if durees:
        ms = lambda valeurs, q: 1000 * valeurs[min(len(valeurs) - 1, int(q * len(valeurs)))]
        print(f"{len(durees) / sum(durees):.0f} images/s ; une image : médiane {ms(durees, .5):.1f} ms, "
              f"99 % sous {ms(durees, .99):.1f} ms, max {ms(durees, 1):.1f} ms ; "
              f"calcul : médiane {ms(calculs, .5):.1f} ms, 99 % sous {ms(calculs, .99):.1f} ms")


if __name__ == "__main__":
    main()
