# Test du lecteur NFC

Arduino Mega 2560 et PN532 V3 en UART (mode HSU, 115200 bauds). Le programme lit l'UID d'une carte et allume la LED de sa couleur.

## Câblage

| PN532 | Mega |
|---|---|
| TXD | RX3, broche 15 |
| RXD | TX3, broche 14 |
| VCC | 5V (si le module l'accepte) |
| GND | GND |

Les deux interrupteurs du PN532 sont sur OFF. LED rouge, verte et bleue : broches 22, 23 et 24, avec une résistance de 330 Ω chacune.

## Bibliothèque

Télécharger [elechouse/PN532](https://github.com/elechouse/PN532) et copier les dossiers `PN532` et `PN532_HSU` dans `Arduino/libraries`.

## Résultat du 31 décembre 2026

| Élément | Résultat |
|---|---|
| Communication | PN532 détecté, firmware 1.6 |
| Carte verte `04:24:D8:0F:CC:2A:81` | reconnue |
| Carte rouge `04:21:37:00:CD:2A:81` | reconnue |
| Carte bleue `04:3A:94:00:CD:2A:81` | **à tester** |
| LED | **à vérifier** |

Si le moniteur série affiche « PN532 introuvable », vérifier que TXD et RXD ne sont pas inversés.
