"""Vérifie la liaison avec la carte : paquets, USB coupé ou parasité, reconnexion.

    python -m unittest
"""

import os
import time
import unittest
from unittest import mock

from liaison import DEFAUT_MEGA, MAGIE, PAQUET, Decoupeur, Liaison, LiaisonMega, LiaisonUsb, crc8, decoder, decoder_ligne_mega


def paquet(seq=1, lien=1, age=5, canaux=(992,) * 16):
    return PAQUET.pack(MAGIE, seq, 1000, age, lien, 99, -60, 8, *canaux)


def trame_usb(**champs):
    p = paquet(**champs)
    return p + bytes([crc8(p)])


class Muette(Liaison):
    """Liaison sans carte : les paquets sont donnés à la main."""

    def _ecouter(self):
        pass


class Paquets(unittest.TestCase):
    def test_taille_du_firmware(self):
        self.assertEqual(PAQUET.size, 52)  # static_assert dans firmware/include/Paquet.h

    def test_crc_de_reference(self):
        self.assertEqual(crc8(b"123456789"), 0xBC)  # valeur publiée pour CRC-8/DVB-S2

    def test_canaux_en_microsecondes(self):
        trame = decoder(paquet(canaux=(172, 992, 1811) + (992,) * 13), 0.0)
        self.assertEqual([round(us) for us in trame.canaux[:3]], [988, 1500, 2012])
        self.assertEqual((trame.lq, trame.rssi, trame.snr), (99, -60, 8))

    def test_paquet_etranger(self):
        self.assertIsNone(decoder(b"JDG?", 0.0))
        self.assertIsNone(decoder(b"XXXX" + paquet()[4:], 0.0))


class Usb(unittest.TestCase):
    def test_octet_par_octet(self):
        d, recus = Decoupeur(), []
        for octet in trame_usb(seq=1) + trame_usb(seq=2):
            recus += d.ajouter(bytes([octet]))
        self.assertEqual([decoder(p, 0).seq for p in recus], [1, 2])

    def test_texte_de_demarrage(self):
        recus = Decoupeur().ajouter(b"ESP-ROM:esp32s3\r\nJDJDG" + trame_usb(seq=7))
        self.assertEqual([decoder(p, 0).seq for p in recus], [7])

    def test_paquet_abime(self):
        abime = bytearray(trame_usb(seq=1))
        abime[30] ^= 0x10
        recus = Decoupeur().ajouter(bytes(abime) + trame_usb(seq=2))
        self.assertEqual([decoder(p, 0).seq for p in recus], [2])

    def test_paquet_tronque(self):
        recus = Decoupeur().ajouter(trame_usb(seq=1)[:20] + trame_usb(seq=2) + trame_usb(seq=3))
        self.assertEqual([decoder(p, 0).seq for p in recus], [2, 3])

    def test_bruit_sans_fin(self):
        d = Decoupeur()
        for _ in range(100):
            self.assertEqual(d.ajouter(b"\x00\xff" * 500), [])
        self.assertLess(len(d.tampon), 100)


@unittest.skipUnless(hasattr(os, "openpty"), "pas de port série virtuel sous Windows")
class PortSerie(unittest.TestCase):
    def envoyer(self, carte, liaison, seq):
        """Une carte qui parle jusqu'à ce que la liaison l'entende."""
        fin = time.monotonic() + 5
        while (liaison.derniere is None or liaison.derniere.seq < seq) and time.monotonic() < fin:
            os.write(carte, trame_usb(seq=seq))
            time.sleep(0.01)
        self.assertEqual((liaison.derniere.seq, liaison.etat()), (seq, "OK"))

    def test_carte_trouvee_puis_rebranchee(self):
        premiere, port_1 = os.openpty()
        seconde, port_2 = os.openpty()
        with mock.patch("liaison.ports_usb", return_value=[os.ttyname(port_1)]) as ports:
            liaison = LiaisonUsb(delai_carte=0.2)
            try:
                self.envoyer(premiere, liaison, 10)
                ports.return_value = [os.ttyname(port_2)]
                os.close(port_1)
                os.close(premiere)  # câble débranché
                time.sleep(0.4)
                self.assertIsNone(liaison.canaux())
                self.envoyer(seconde, liaison, 20)
            finally:
                liaison.fermer()
                os.close(port_2)
                os.close(seconde)


class Etats(unittest.TestCase):
    def setUp(self):
        self.liaison = Muette(delai_radio=0.2, delai_carte=0.05)

    def test_sans_carte(self):
        self.assertIsNone(self.liaison.canaux())
        self.assertEqual(self.liaison.etat(), "carte introuvable")

    def test_radio_perdue(self):
        for champs in ({"lien": 0}, {"age": 300}):
            self.liaison._recevoir(paquet(seq=self.liaison.recus + 1, **champs), "COM5")
            self.assertEqual(self.liaison.etat(), "radio perdue")
            self.assertIsNone(self.liaison.canaux())

    def test_carte_debranchee(self):
        self.liaison._recevoir(paquet(), "COM5")
        self.assertEqual(len(self.liaison.canaux()), 16)
        time.sleep(0.08)
        self.assertIsNone(self.liaison.canaux())

    def test_pertes_et_redemarrage(self):
        for seq in (1000, 1003, 1003, 1002, 0, 1):
            self.liaison._recevoir(paquet(seq=seq), "COM5")
        self.assertEqual((self.liaison.recus, self.liaison.perdus), (4, 2))
        self.assertEqual(self.liaison.derniere.seq, 1)


class MegaTexte(unittest.TestCase):
    def test_decodage_ligne_canaux(self):
        lien, bruts = decoder_ligne_mega("CH1: 172  CH2: 992  CH3: 1811  CH4: 992\r\n", DEFAUT_MEGA)
        self.assertTrue(lien)
        self.assertEqual(bruts[:4], (172, 992, 1811, 992))
        self.assertEqual(bruts[4:], DEFAUT_MEGA[4:])

    def test_decodage_signal_perdu_et_bruit(self):
        lien, bruts = decoder_ligne_mega("Signal perdu - En attente...\r\n", DEFAUT_MEGA)
        self.assertFalse(lien)
        self.assertEqual(bruts, DEFAUT_MEGA)
        self.assertIsNone(decoder_ligne_mega("Pret - En attente de donnees sur RX1 (pin 19)...\r\n", DEFAUT_MEGA))

    def test_liaison_mega_reste_active_sans_mouvement(self):
        class MegaMuette(LiaisonMega):
            def _ecouter(self):
                pass

        m = MegaMuette()
        m._connecte = True
        self.assertEqual(m.etat(), "en attente du signal")
        self.assertTrue(m._recevoir_ligne("CH1: 992  CH2: 1811  CH3: 992  CH4: 172", "COM5"))
        self.assertEqual(m.etat(), "OK")
        self.assertEqual([round(us) for us in m.canaux()[:4]], [1500, 2012, 1500, 988])
        # Aucun nouveau paquet pendant 0,6 s (manches immobiles) : la liaison reste OK.
        time.sleep(0.05)
        self.assertEqual(m.etat(), "OK")
        # Signal perdu annoncé par la Mega -> radio perdue.
        m._recevoir_ligne("Signal perdu - En attente...", "COM5")
        self.assertEqual(m.etat(), "radio perdue")
        self.assertIsNone(m.canaux())


if __name__ == "__main__":
    unittest.main()
