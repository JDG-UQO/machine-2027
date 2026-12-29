// Lit la RadioMaster T8L par un récepteur ExpressLRS (protocole CRSF) et envoie ses canaux
// au simulateur, par USB ou par Wi-Fi. Ce programme ne commande aucun moteur.
//
// Branchement du récepteur (TX et RX se croisent) :
//
//   Récepteur | ESP32-S3 | Arduino Mega
//   ----------+----------+--------------------------------------------------------------
//   T (TX)    | GPIO18   | 19 (RX1)
//   R (RX)    | GPIO17   | laisser débranché : la Mega sort du 5 V, le récepteur veut 3,3 V
//   GND       | GND      | GND
//   5V        | 5V       | 5V
//
// En USB, le port série ne transporte que des paquets binaires : pour voir les canaux,
// lancer `python liaison.py` au lieu du moniteur série.

#include <Arduino.h>

#include "Crsf.h"
#include "Paquet.h"

#ifdef LIAISON_WIFI
#include "LiaisonWifi.h"
LiaisonWifi wifi;
#endif

const uint32_t DELAI_RADIO_MS = 500;  // sans canaux depuis ce temps : radio perdue

DecodeurCrsf crsf;
bool dejaRecu = false;
uint32_t derniersCanauxMs = 0;

void setup() {
  Serial.begin(115200);
#ifdef ESP32
  const int VERS_RECEPTEUR = 17, DEPUIS_RECEPTEUR = 18;
  Serial1.setRxBufferSize(1024);  // avant begin()
  Serial1.begin(CRSF_BAUD, SERIAL_8N1, DEPUIS_RECEPTEUR, VERS_RECEPTEUR);
#else
  Serial1.begin(CRSF_BAUD);
#endif
#ifdef LIAISON_WIFI
  wifi.demarrer();
#endif
}

void loop() {
  static uint32_t dernierEnvoiMs = 0;

  while (Serial1.available()) {
    if (crsf.ajouter(Serial1.read()) == DecodeurCrsf::Evenement::Canaux) {
      dejaRecu = true;
      derniersCanauxMs = millis();
    }
  }

  const uint32_t maintenant = millis();
  if (maintenant - dernierEnvoiMs < PERIODE_ENVOI_MS) return;
  dernierEnvoiMs = maintenant;

  const uint32_t age = dejaRecu ? maintenant - derniersCanauxMs : 0xFFFF;
  const Paquet p = preparerPaquet(crsf, dejaRecu && age <= DELAI_RADIO_MS, age, maintenant);
#ifdef LIAISON_WIFI
  wifi.envoyer(p, maintenant);
#else
  // Le CRC permet à l'ordinateur d'écarter un paquet abîmé ou pris en route.
  const uint8_t *octets = reinterpret_cast<const uint8_t *>(&p);
  Serial.write(octets, sizeof(p));
  Serial.write(crc8(octets, sizeof(p)));
#endif
}
