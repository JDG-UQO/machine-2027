#pragma once
// Décodeur CRSF, le protocole série des récepteurs ExpressLRS.
// Trame : [0xC8] [longueur] [type] [données...] [crc8]
//   la longueur compte type + données + crc ; le crc porte sur type + données.
// Aucune dépendance à Arduino : lui donner les octets, lire les champs publics.

#include <stdint.h>
#include <string.h>

// Doit être égale à la vitesse réglée sur la page web du récepteur (420000 par défaut).
// À 115200, il passe environ 440 trames/s : assez jusqu'à 333 Hz, trop peu à 500 Hz.
const uint32_t CRSF_BAUD = 115200;  // 8N1
const uint8_t CRSF_NB_CANAUX = 16;

// Valeurs brutes des canaux : 172 = -100 %, 992 = centre, 1811 = +100 %.
const uint16_t CRSF_CENTRE = 992;

// CRC-8/DVB-S2, polynôme 0xD5.
inline uint8_t crc8(const uint8_t *donnees, uint8_t longueur) {
  uint8_t crc = 0;
  while (longueur--) {
    crc ^= *donnees++;
    for (uint8_t i = 0; i < 8; i++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

struct QualiteLien {
  int16_t rssiDbm;  // antenne active, par exemple -60 (plus proche de 0 = plus fort)
  uint8_t qualite;  // % de paquets reçus, 0 = pas de liaison radio
  int8_t snrDb;
};

class DecodeurCrsf {
 public:
  enum class Evenement { Aucun, Canaux, Qualite };

  uint16_t canaux[CRSF_NB_CANAUX] = {};
  QualiteLien lien = {};

  // Ajoute un octet reçu. Rend ce qui vient d'être mis à jour, si une trame se termine.
  Evenement ajouter(uint8_t octet) {
    tampon_[nombre_++] = octet;
    Evenement evenement = Evenement::Aucun;
    // En boucle : retirer un mauvais octet peut découvrir une trame complète derrière lui.
    while (nombre_ > 0) {
      if (tampon_[0] != SYNCHRO) {
        retirer(1);
        continue;
      }
      if (nombre_ < 2) break;
      const uint8_t longueur = tampon_[1];
      if (longueur < 2 || longueur > TRAME_MAX - 2) {
        retirer(1);
        continue;
      }
      if (nombre_ < longueur + 2) break;  // trame incomplète
      if (crc8(&tampon_[2], longueur - 1) != tampon_[longueur + 1]) {
        retirer(1);  // ce 0xC8 était peut-être une donnée : chercher le suivant
        continue;
      }
      const Evenement e = decoder(tampon_[2], &tampon_[3], longueur - 2);
      if (e != Evenement::Aucun) evenement = e;
      retirer(longueur + 2);
    }
    return evenement;
  }

 private:
  static const uint8_t SYNCHRO = 0xC8;
  static const uint8_t TRAME_MAX = 64;
  static const uint8_t TYPE_QUALITE = 0x14;
  static const uint8_t TYPE_CANAUX = 0x16;

  uint8_t tampon_[TRAME_MAX];
  uint8_t nombre_ = 0;

  void retirer(uint8_t n) {
    nombre_ -= n;
    memmove(tampon_, tampon_ + n, nombre_);
  }

  Evenement decoder(uint8_t type, const uint8_t *p, uint8_t longueur) {
    if (type == TYPE_CANAUX && longueur == 22) {
      // 16 canaux de 11 bits à la suite, bit de poids faible en premier.
      uint32_t bits = 0;
      uint8_t nbBits = 0, canal = 0;
      for (uint8_t i = 0; i < longueur; i++) {
        bits |= (uint32_t)p[i] << nbBits;
        nbBits += 8;
        if (nbBits >= 11) {
          canaux[canal++] = bits & 0x7FF;
          bits >>= 11;
          nbBits -= 11;
        }
      }
      return Evenement::Canaux;
    }
    if (type == TYPE_QUALITE && longueur >= 10) {
      // p[0], p[1] : RSSI de chaque antenne en positif (60 = -60 dBm). p[4] : antenne active.
      // Un récepteur à une seule antenne ne remplit que p[0].
      lien.rssiDbm = -(int16_t)(p[4] ? p[1] : p[0]);
      lien.qualite = p[2];
      lien.snrDb = (int8_t)p[3];
      return Evenement::Qualite;
    }
    return Evenement::Aucun;
  }
};
