"""Séquence de commandes automatique, sans radio ni carte (simuler.py --source demo).

Lancé seul, joue la même séquence en Wi-Fi comme le ferait un ESP32 :
    python emetteur_test.py          puis, dans un autre terminal :
    python simuler.py --source wifi --esp 127.0.0.1
"""

import socket
import time

from commande import charger_carte, charger_config
from liaison import BONJOUR, MAGIE, PAQUET, crsf_vers_us

# (durée en s, commandes changées). Manches : -1 à +1 ; le reste : 0 à 1. None = radio éteinte.
SEQUENCE = (
    (1.0, {"SB": 1, "SC": 0.5, "S1": 1}),
    (0.5, {"SB": 0}),
    (0.6, {"gauche_horizontal": -1}),
    (0.5, {"gauche_horizontal": 0}),
    (1.2, {"droit_vertical": 1, "droit_horizontal": -0.5}),
    (0.5, {"droit_vertical": 0, "droit_horizontal": 0}),
    (1.2, {"droit_vertical": -1, "droit_horizontal": 0.5}),
    (0.5, {"droit_vertical": 0, "droit_horizontal": 0}),
    (0.5, {"SB": 0.5}),
    (0.7, {"droit_vertical": 1, "gauche_horizontal": 1, "SA": 1}),
    (0.9, {"droit_vertical": 0}),
    (1.2, {"gauche_horizontal": 0, "SC": 1}),
    (1.2, {"SA": 0, "SC": 0.5}),
    (0.9, {"droit_vertical": -1, "SD": 1}),
    (0.3, {"droit_vertical": 0, "SD": 0}),
    (2.0, {"SE": 1}),
    (1.0, None),
    (0.5, {"SE": 0}),
)


def sequence(carte):
    """Séquence de canaux CRSF commune à la démo locale et au faux ESP32."""
    while True:
        etat = dict.fromkeys(carte, 0.0)
        canaux = [992] * 16
        for duree, commandes in SEQUENCE:
            etat.update(commandes or {})
            for nom, valeur in etat.items():
                voie = carte[nom]
                if nom.startswith(("droit", "gauche")):
                    bout = voie.maxi if valeur > 0 else voie.mini
                    us = voie.centre + abs(valeur) * (bout - voie.centre)
                else:
                    us = voie.mini + valeur * (voie.maxi - voie.mini)
                canaux[voie.canal - 1] = round(992 + (us - 1500) / 0.625)
            yield duree, tuple(canaux) if commandes is not None else None


class Demo:
    """Même scénario à l'horloge de la simulation, sans socket."""
    nom = "Démo"
    neutre = "Remettre les manches au centre"
    derniere = None

    def __init__(self, carte, dt):
        self.etapes = sequence(carte)
        self.dt = dt
        self.reste = 0
        self.valeurs = None

    def canaux(self):
        if self.reste == 0:
            duree, bruts = next(self.etapes)
            self.reste = round(duree / self.dt)
            self.valeurs = tuple(map(crsf_vers_us, bruts)) if bruts else None
        self.reste -= 1
        return self.valeurs

    def etat(self):
        return "OK" if self.valeurs else "signal coupé"

    def fermer(self):
        pass


def main():
    config = charger_config()
    carte, port = charger_carte(config), config["liaison"]["port_wifi"]
    prise = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    prise.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    prise.bind(("", port))
    prise.setblocking(False)
    print(f"Faux ESP32 sur le port {port}, Ctrl+C pour arrêter")
    clients, seq, debut = {}, 0, time.monotonic()
    dernier_canal = 0.0
    try:
        for duree, canaux in sequence(carte):
            if canaux is not None:
                derniers = canaux
            fin = time.monotonic() + duree
            while (t := time.monotonic()) < fin:
                try:
                    while True:
                        message, adresse = prise.recvfrom(64)
                        if message == BONJOUR:
                            clients[adresse] = t
                except BlockingIOError:
                    pass
                if canaux is not None:
                    dernier_canal = t
                age = t - dernier_canal
                paquet = PAQUET.pack(MAGIE, seq, int((t - debut) * 1000), int(age * 1000), age < 0.5,
                                     99 if age < 0.5 else 0, -40, 12, *derniers)
                seq += 1
                for adresse, vu in clients.items():
                    if t - vu < 3:
                        prise.sendto(paquet, adresse)
                time.sleep(0.01)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
