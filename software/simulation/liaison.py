"""Réception des canaux de la radio, lus par la carte (dossier firmware/).

USB (par défaut) : la carte ESP32-S3 ou Arduino Mega envoie un paquet 100 fois par seconde.
Wi-Fi (ESP32-S3 seulement) : le PC se signale toutes les secondes (« JDG? ») et la carte
lui répond. Les deux liaisons transportent le même paquet.

Lancé seul, affiche ce qui arrive :  python liaison.py
"""

import argparse
import re
import socket
import struct
import threading
import time
from dataclasses import dataclass

BONJOUR = b"JDG?"
MAGIE = b"JDG1"
# Même disposition que Paquet dans firmware/include/Paquet.h.
PAQUET = struct.Struct("<4sIIHBBhbx16H")
PERIODE_BONJOUR = 1.0
VITESSE_USB = 115200
# Format texte du sketch Arduino Mega : "CH1: 992  CH2: 992  CH3: 992  CH4: 992" (extensible jusqu'à CH16).
MOTIF_MEGA = re.compile(r"CH(\d+)\s*:\s*(\d+)", re.IGNORECASE)
# Canaux par défaut (CRSF brut) pour les voies non envoyées par le sketch Mega 4 canaux :
# CH1..4 au centre (992), SE=0 (1792), SA=0 (192), SB=Conduite (1792), SC=0° (992), SD=0 (192), S1=100% (1792).
DEFAUT_MEGA = (992, 992, 992, 992, 1792, 192, 1792, 992, 192, 1792, 992, 992, 992, 992, 992, 992)
# Fabricants des puces USB qu'on trouve sur les cartes Arduino et ESP32.
FABRICANTS = {0x2341: "Arduino", 0x2A03: "Arduino", 0x1A86: "CH340", 0x10C4: "CP210x",
              0x0403: "FTDI", 0x303A: "Espressif"}


def crsf_vers_us(brut):
    """172 -> 988 µs, 992 -> 1500 µs, 1811 -> 2011 µs."""
    return 1500 + (brut - 992) * 0.625


@dataclass(frozen=True)
class Trame:
    recue: float  # time.monotonic() du PC
    seq: int
    temps_ms: int
    age_ms: int  # âge des canaux quand la carte a envoyé le paquet
    lien: bool
    lq: int
    rssi: int
    snr: int
    canaux: tuple  # 16 valeurs en µs


def decoder(donnees, recue):
    if len(donnees) != PAQUET.size:
        return None
    magie, seq, temps_ms, age_ms, lien, lq, rssi, snr, *bruts = PAQUET.unpack(donnees)
    if magie != MAGIE:
        return None
    return Trame(recue, seq, temps_ms, age_ms, bool(lien), lq, rssi, snr,
                 tuple(crsf_vers_us(b) for b in bruts))


def crc8(donnees):
    """CRC-8/DVB-S2, le même que celui du protocole CRSF."""
    crc = 0
    for octet in donnees:
        crc ^= octet
        for _ in range(8):
            crc = (crc << 1 ^ 0xD5) & 0xFF if crc & 0x80 else crc << 1
    return crc


class Decoupeur:
    """Retrouve les paquets dans le flot d'octets du port série.

    L'USB coupe les paquets n'importe où et une carte qui démarre écrit du texte : on cherche
    le début « JDG1 », puis on vérifie le CRC placé juste après le paquet.
    """

    def __init__(self):
        self.tampon = bytearray()

    def ajouter(self, octets):
        """Rend la liste des paquets complets et valides."""
        self.tampon += octets
        paquets = []
        while (debut := self.tampon.find(MAGIE)) >= 0:
            del self.tampon[:debut]
            if len(self.tampon) <= PAQUET.size:
                return paquets
            paquet = bytes(self.tampon[:PAQUET.size])
            if crc8(paquet) == self.tampon[PAQUET.size]:
                paquets.append(paquet)
                del self.tampon[:PAQUET.size + 1]
            else:
                del self.tampon[:1]  # faux départ : chercher le suivant
        del self.tampon[:-(len(MAGIE) - 1)]
        return paquets


class Liaison:
    """Écoute dans un fil séparé ; `derniere` est toujours la trame la plus récente."""

    nom = "Radio"
    neutre = "Remettre les manches au centre"
    absente, perdue = "carte introuvable", "carte perdue"

    def __init__(self, delai_radio=0.2, delai_carte=0.5):
        self.delai_radio, self.delai_carte = delai_radio, delai_carte
        self.derniere = None
        self.adresse = None
        self.recus = self.perdus = 0
        self._stop = threading.Event()
        self._fil = threading.Thread(target=self._ecouter, daemon=True)
        self._fil.start()

    def _ecouter(self):
        raise NotImplementedError

    def _recevoir(self, donnees, adresse):
        trame = decoder(donnees, time.monotonic())
        if trame is None:
            return
        avant = self.derniere
        if avant is not None and adresse == self.adresse:
            saut = trame.seq - avant.seq
            if -100 < saut <= 0:
                return  # paquet doublé ou arrivé en retard
            if saut > 0:  # sinon la carte a redémarré
                self.perdus += saut - 1
        self.adresse = adresse
        self.recus += 1
        self.derniere = trame

    def canaux(self):
        """Canaux en µs, ou None si la radio ou la carte est muette depuis trop longtemps."""
        trame = self.derniere
        return trame.canaux if self.etat() == "OK" else None

    def etat(self):
        trame = self.derniere
        if trame is None:
            return self.absente
        if time.monotonic() - trame.recue > self.delai_carte:
            return self.perdue
        if not trame.lien or trame.age_ms > self.delai_radio * 1000:
            return "radio perdue"
        return "OK"

    def fermer(self):
        self._stop.set()
        self._fil.join(timeout=2)


def ports_usb():
    """Ports série des cartes reconnues, Arduino et ESP32."""
    from serial.tools import list_ports
    return [p.device for p in list_ports.comports() if p.vid in FABRICANTS]


class LiaisonUsb(Liaison):
    """Essaie chaque port jusqu'à trouver celui qui envoie des paquets ; se reconnecte seule."""

    nom, perdue = "ESP32 USB", "USB perdu"
    ESSAI = 4.0  # s : une Mega redémarre à l'ouverture du port et met 2 s à répondre

    def __init__(self, port=None, delai_radio=0.2, delai_carte=0.5):
        self.port = port
        self.probleme = None
        super().__init__(delai_radio, delai_carte)

    def etat(self):
        etat = super().etat()
        return self.probleme if etat != "OK" and self.probleme else etat

    def _ecouter(self):
        import serial
        while not self._stop.is_set():
            ports = [self.port] if self.port else ports_usb()
            for port in ports:
                if self._stop.is_set():
                    return
                try:
                    with serial.Serial(port, VITESSE_USB, timeout=0.05) as prise:
                        self.probleme = None
                        self._lire(prise, port)
                except (OSError, serial.SerialException) as erreur:
                    refus = "ermission" in str(erreur) or "ccess is denied" in str(erreur)
                    self.probleme = f"{port} : accès refusé ou port déjà ouvert" if refus else None
            self._stop.wait(0.5)

    def _lire(self, prise, port):
        decoupeur, dernier = Decoupeur(), time.monotonic()
        while not self._stop.is_set() and time.monotonic() - dernier < self.ESSAI:
            for paquet in decoupeur.ajouter(prise.read(max(1, prise.in_waiting))):
                self._recevoir(paquet, port)
                dernier = time.monotonic()


def decoder_ligne_mega(ligne, bruts):
    """Analyse une ligne texte du sketch Arduino Mega.

    Retourne `(lien, nouveaux_bruts)` ou `None` si la ligne n'est pas reconnue.
    """
    texte = ligne.strip()
    if not texte:
        return None
    if "signal perdu" in texte.lower():
        return False, tuple(bruts)
    paires = MOTIF_MEGA.findall(texte)
    if not paires:
        return None
    maj = list(bruts)
    for num, val in paires:
        idx = int(num) - 1
        if 0 <= idx < 16:
            maj[idx] = int(val)
    return True, tuple(maj)


class LiaisonMega(LiaisonUsb):
    """Réception texte USB (115200 bauds) du sketch Arduino Mega (CH1..CH4 sur changement)."""

    nom, perdue = "Arduino Mega", "Mega perdue"
    ESSAI = 5.0

    def __init__(self, port=None, delai_radio=0.5, delai_carte=0.5):
        self._bruts = list(DEFAUT_MEGA)
        self._connecte = False
        super().__init__(port, delai_radio, delai_carte)

    def etat(self):
        if self.probleme and not self._connecte:
            return self.probleme
        trame = self.derniere
        if not self._connecte:
            return self.absente if trame is None else self.perdue
        if trame is None:
            return "en attente du signal"
        return "OK" if trame.lien else "radio perdue"

    def _recevoir_ligne(self, ligne, port):
        resultat = decoder_ligne_mega(ligne, self._bruts)
        if resultat is None:
            return "pret" in ligne.lower()
        lien, bruts = resultat
        self._bruts = list(bruts)
        self.adresse = port
        self.recus += 1
        self.derniere = Trame(
            time.monotonic(), self.recus, 0, 0, lien, 0, 0, 0,
            tuple(crsf_vers_us(b) for b in bruts),
        )
        return True

    def _lire(self, prise, port):
        tampon = bytearray()
        debut = time.monotonic()
        reconnue = False
        try:
            while not self._stop.is_set():
                octets = prise.read(max(1, prise.in_waiting))
                if octets:
                    tampon += octets
                    while (fin := tampon.find(b"\n")) >= 0:
                        ligne = bytes(tampon[:fin]).decode("utf-8", errors="ignore")
                        del tampon[:fin + 1]
                        if self._recevoir_ligne(ligne, port):
                            reconnue = True
                            self._connecte = True
                elif not reconnue and time.monotonic() - debut >= self.ESSAI:
                    return
        finally:
            self._connecte = False


class LiaisonWifi(Liaison):
    nom, perdue = "Radio Wi-Fi", "Wi-Fi perdu"

    def __init__(self, esp=None, port=4210, delai_radio=0.2, delai_carte=0.5):
        self.esp, self.port = esp, port
        self._prise = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._prise.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self._prise.bind(("", 0))
        self._prise.settimeout(0.2)
        super().__init__(delai_radio, delai_carte)

    def _saluer(self):
        # Une fois l'ESP32 trouvé, on lui parle directement ; s'il se tait (redémarrage,
        # nouvelle adresse), on relance l'appel général.
        perdu = self.derniere is None or time.monotonic() - self.derniere.recue > 2
        cible = self.esp or (self.adresse if self.adresse and not perdu else "255.255.255.255")
        try:
            self._prise.sendto(BONJOUR, (cible, self.port))
        except OSError:
            pass  # réseau absent : on réessaie à la prochaine période

    def _ecouter(self):
        prochain = 0.0
        while not self._stop.is_set():
            if time.monotonic() >= prochain:
                self._saluer()
                prochain = time.monotonic() + PERIODE_BONJOUR
            try:
                donnees, (ip, _) = self._prise.recvfrom(256)
            except TimeoutError:
                continue
            except OSError:
                if not self._stop.is_set():
                    time.sleep(0.2)
                continue
            self._recevoir(donnees, ip)

    def fermer(self):
        super().fermer()
        self._prise.close()


def ajouter_options(options):
    options.add_argument("--port", help="port USB de la carte, par exemple COM5 ou /dev/ttyACM0 (sinon : recherche)")
    options.add_argument("--esp", help="adresse IP de l'ESP32 en Wi-Fi (sinon : recherche)")


def ouvrir(source, args, config):
    reglages = config["liaison"]
    delais = reglages["delai_radio_s"], reglages["delai_carte_s"]
    if source == "wifi":
        return LiaisonWifi(args.esp, reglages["port_wifi"], *delais)
    if source == "mega":
        return LiaisonMega(args.port, *delais)
    return LiaisonUsb(args.port, *delais)


def main():
    from commande import charger_config
    options = argparse.ArgumentParser(description="Affiche les canaux reçus de la carte.")
    options.add_argument("--source", choices=("usb", "wifi", "mega"), default="usb")
    options.add_argument("--duree", type=float, default=float("inf"), help="secondes, puis bilan")
    ajouter_options(options)
    args = options.parse_args()

    liaison = ouvrir(args.source, args, charger_config())
    debut = time.monotonic()
    ecarts, precedente = [], None
    affichage = 0.0
    try:
        while time.monotonic() - debut < args.duree:
            trame = liaison.derniere
            if trame is not None and trame is not precedente:
                if precedente is not None:
                    ecarts.append((trame.recue - precedente.recue) * 1000)
                precedente = trame
            if time.monotonic() - affichage > 0.2:
                affichage = time.monotonic()
                texte = liaison.etat()
                if trame is not None:
                    texte += f" {liaison.adresse} LQ={trame.lq}% {trame.rssi}dBm | "
                    texte += " ".join(f"{i}:{us:.0f}" for i, us in enumerate(trame.canaux, 1))
                print("\r" + texte.ljust(150), end="", flush=True)
            time.sleep(0.001)
    except KeyboardInterrupt:
        pass
    liaison.fermer()
    print()
    if ecarts:
        ecarts.sort()
        total = liaison.recus + liaison.perdus
        print(f"{liaison.recus} paquets, {100 * liaison.perdus / total:.1f} % perdus ; "
              f"écart médian {ecarts[len(ecarts) // 2]:.1f} ms, "
              f"99 % sous {ecarts[int(len(ecarts) * 0.99)]:.1f} ms, max {ecarts[-1]:.1f} ms")


if __name__ == "__main__":
    main()
