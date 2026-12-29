#pragma once
// Envoi des paquets par le réseau Wi-Fi local, pour les essais au banc seulement.
//
// Aucune adresse à régler :
//   1. l'ordinateur diffuse « JDG? » sur le port UDP 4210, une fois par seconde ;
//   2. l'ESP32 lui répond directement (la diffusion est lente et irrégulière en Wi-Fi) ;
//   3. un ordinateur muet depuis DELAI_CLIENT_MS est oublié.

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "Paquet.h"

#if __has_include("WifiSecrets.h")
#include "WifiSecrets.h"
#else
#error "Copier include/WifiSecrets.example.h sous le nom include/WifiSecrets.h et le remplir"
#endif

const uint16_t PORT_UDP = 4210;
const uint32_t DELAI_CLIENT_MS = 3000;
const uint8_t CLIENTS_MAX = 4;

class LiaisonWifi {
 public:
  void demarrer() {
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);  // rend la main tout de suite
    WiFi.setSleep(false);  // l'économie d'énergie ajouterait jusqu'à 100 ms de retard
  }

  // À appeler avant chaque envoi. N'attend jamais le réseau.
  void envoyer(const Paquet &p, uint32_t maintenant) {
    const bool connecte = WiFi.status() == WL_CONNECTED;
    if (connecte != connecte_) {
      connecte_ = connecte;
      if (connecte) {
        udp_.begin(PORT_UDP);
        Serial.printf("[WIFI] connecté, adresse %s\n", WiFi.localIP().toString().c_str());
      } else {
        udp_.stop();
        Serial.println("[WIFI] déconnecté, nouvel essai");
      }
    }
    if (!connecte) return;
    lireBonjours(maintenant);
    for (const Client &c : clients_) {
      if (c.port == 0) continue;
      udp_.beginPacket(c.ip, c.port);
      udp_.write(reinterpret_cast<const uint8_t *>(&p), sizeof(p));
      udp_.endPacket();
    }
  }

 private:
  struct Client {
    IPAddress ip;
    uint16_t port = 0;  // 0 = place libre
    uint32_t dernierBonjourMs = 0;
  };

  WiFiUDP udp_;
  Client clients_[CLIENTS_MAX];
  bool connecte_ = false;

  void lireBonjours(uint32_t maintenant) {
    while (udp_.parsePacket() > 0) {
      char bonjour[4] = {};
      udp_.read(bonjour, sizeof(bonjour));
      if (memcmp(bonjour, "JDG?", 4) == 0) retenir(udp_.remoteIP(), udp_.remotePort(), maintenant);
    }
    for (Client &c : clients_) {
      if (c.port != 0 && maintenant - c.dernierBonjourMs > DELAI_CLIENT_MS) c.port = 0;
    }
  }

  void retenir(IPAddress ip, uint16_t port, uint32_t maintenant) {
    Client *place = nullptr;
    for (Client &c : clients_) {
      if (c.port == port && c.ip == ip) {
        c.dernierBonjourMs = maintenant;
        return;
      }
      if (c.port == 0 && place == nullptr) place = &c;
    }
    if (place == nullptr) return;  // complet : l'ordinateur redemandera
    place->ip = ip;
    place->port = port;
    place->dernierBonjourMs = maintenant;
    Serial.printf("[WIFI] envoi vers %s\n", ip.toString().c_str());
  }
};
