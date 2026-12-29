"""Trouve le canal de chaque commande de la radio et l'enregistre dans canaux.json.

    python identifier_canaux.py

Inutile avec la T8L de l'équipe, déjà mesurée dans config.toml. À faire pour une autre radio
ou si le mappage change. Suivre les consignes affichées ; rien à taper après le départ.
"""

import argparse
import json
import time

from commande import ICI, US_CENTRE, charger_config
from liaison import ajouter_options, ouvrir

CANAUX_UTILES = 14  # ELRS met la qualité du lien et le RSSI sur CH15 et CH16
SEUIL_US = 250
STABLE_S = 0.5

# (commande, consigne, revient au repos quand on lâche)
ETAPES = (
    ("droit_vertical", "Manche DROIT à fond vers le HAUT, et tiens-le", True),
    ("droit_horizontal", "Manche DROIT à fond vers la DROITE, et tiens-le", True),
    ("gauche_horizontal", "Manche GAUCHE à fond vers la DROITE, et tiens-le", True),
    ("SA", "Bouton SA (ouvrir la pince) maintenu enfoncé", True),
    ("SD", "Bouton SD (fermer la pince) maintenu enfoncé", True),
    ("SB", "Interrupteur SB en position 3 (Arrêt), à l'opposé du départ", False),
    ("SC", "Interrupteur SC en position 3 (roulis +90°), à l'opposé du départ", False),
    ("SE", "Bascule l'interrupteur SE", False),
    ("S1", "Molette S1 à fond, du côté vitesse MAXIMALE", False),
)
MANCHES = ("droit_vertical", "droit_horizontal", "gauche_horizontal")


def plage(nom, repos, bout):
    """Plage du canal, en µs, d'après sa valeur au départ et au bout du geste.

    Les canaux ELRS sont symétriques autour de 1500 µs. Manches, SB, SC et S1 : l'autre
    bout se déduit de celui qu'on a vu. Un interrupteur laissé au milieu au départ ne
    fausse donc pas la mesure.
    """
    if nom in MANCHES:
        mini, centre = 2 * repos - bout, repos
    elif nom in ("SB", "SC", "S1"):
        mini, centre = 2 * US_CENTRE - bout, US_CENTRE
    else:
        mini, centre = repos, (repos + bout) / 2
    return {"mini": round(mini), "centre": round(centre), "maxi": round(bout)}


def lire(liaison):
    while (canaux := liaison.canaux()) is None:
        print(f"\r  en attente : {liaison.etat()}".ljust(60), end="", flush=True)
        time.sleep(0.2)
    return canaux


def stable(liaison, condition, delai=float("inf")):
    """Canaux dès que `condition(canaux)` donne le même résultat, sans bouger, pendant STABLE_S."""
    fin, depuis, reference, trouve = time.monotonic() + delai, None, None, None
    while time.monotonic() < fin:
        canaux = lire(liaison)
        resultat = condition(canaux)
        immobile = reference is not None and all(
            abs(a - b) < 15 for a, b in zip(canaux[:CANAUX_UTILES], reference[:CANAUX_UTILES]))
        if resultat is None or resultat != trouve or not immobile:
            depuis, reference, trouve = time.monotonic(), canaux, resultat
        elif time.monotonic() - depuis > STABLE_S:
            return canaux, resultat
        time.sleep(0.01)
    return None, None


def main():
    options = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    options.add_argument("--source", choices=("usb", "wifi"), default="usb")
    ajouter_options(options)
    args = options.parse_args()
    liaison = ouvrir(args.source, args, charger_config())

    print("Position de départ :")
    print("  - les manches au centre (le gauche peut rester en bas)")
    print("  - SB en position 1 (Conduite) et SC en position 1 (roulis -90°)")
    print("  - la molette S1 au minimum, SA et SD relâchés")
    input("Entrée quand c'est prêt... ")
    repos, _ = stable(liaison, lambda canaux: True)

    voies, pris = {}, set()
    for nom, consigne, revient in ETAPES:
        def bouge(canaux):
            ecarts = {i: abs(canaux[i] - repos[i]) for i in range(CANAUX_UTILES) if i not in pris}
            canal = max(ecarts, key=ecarts.get)
            return canal if ecarts[canal] > SEUIL_US else None

        print(f"\n> {consigne}")
        canaux, i = stable(liaison, bouge)
        pris.add(i)
        voies[nom] = {"canal": i + 1, **plage(nom, repos[i], canaux[i])}
        print(f"  CH{i + 1} : de {voies[nom]['mini']} à {voies[nom]['maxi']} µs")
        if revient:
            print("  Relâche.")
            canaux, _ = stable(liaison, lambda c: True if abs(c[i] - repos[i]) < 60 else None, delai=6)
            if canaux is None:
                print(f"  Attention : {nom} ne revient pas au repos. Dans la configuration web de la T8L,")
                print("  onglet Device, son « Key Mode » doit être sur Click.")
    liaison.fermer()

    if voies["SB"]["canal"] == 5 or voies["SC"]["canal"] == 5:
        print("\nAttention : CH5 n'a que deux états en ELRS. Déplacer SB ou SC sur un autre canal de la T8L.")
    lignes = ",\n".join(f'  "{nom}": {json.dumps(v)}' for nom, v in voies.items())
    (ICI / "canaux.json").write_text("{\n" + lignes + "\n}\n", encoding="utf-8")
    print("\ncanaux.json enregistré. Remets SB et S1 où tu veux, puis lance simuler.py.")


if __name__ == "__main__":
    main()
