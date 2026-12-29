#pragma once
// Paquet envoyé au simulateur, le même en USB et en Wi-Fi.

#include "Crsf.h"

const uint32_t PERIODE_ENVOI_MS = 10;  // 100 paquets par seconde

// 52 octets, petit-boutiste. liaison.py décode la même disposition : changer les deux
// ensemble, ainsi que la signature.
struct __attribute__((packed)) Paquet {
  char signature[4];       // "JDG1"
  uint32_t numero;         // +1 par paquet : un saut est un paquet perdu
  uint32_t tempsMs;        // millis() de la carte
  uint16_t ageCanauxMs;    // temps depuis la dernière trame radio, 0xFFFF = jamais
  uint8_t lienActif;       // 0 quand la radio est perdue
  uint8_t qualite;         // %
  int16_t rssiDbm;
  int8_t snrDb;
  uint8_t reserve;
  uint16_t canaux[CRSF_NB_CANAUX];  // valeurs CRSF brutes, 172 à 1811
};
static_assert(sizeof(Paquet) == 52, "garder la même taille que dans liaison.py");

inline Paquet preparerPaquet(const DecodeurCrsf &crsf, bool lienActif, uint32_t ageMs, uint32_t maintenant) {
  static uint32_t numero = 0;
  Paquet p = {};
  memcpy(p.signature, "JDG1", 4);
  p.numero = numero++;
  p.tempsMs = maintenant;
  p.ageCanauxMs = ageMs < 0xFFFF ? ageMs : 0xFFFF;
  p.lienActif = lienActif;
  p.qualite = crsf.lien.qualite;
  p.rssiDbm = crsf.lien.rssiDbm;
  p.snrDb = crsf.lien.snrDb;
  memcpy(p.canaux, crsf.canaux, sizeof(p.canaux));
  return p;
}
