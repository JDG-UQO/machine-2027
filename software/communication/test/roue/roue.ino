/*
  Test roues mecanum par radio RadioMaster T8L (Mode Christ)
  ESP32 DevKit V1 + Recepteur ExpressLRS (CRSF sur RX2) + 4 drivers DRV8825

  Cablage moteurs (4 ENA separes, STEP commun) :
              M1  M2  M3  M4
    DIR   ->  23  21  19  18
    ENA   ->  25  26  27  33
    STEP  ->  22 (commun aux 4 drivers)
    GND ESP32 relie au GND des drivers

  Cablage recepteur ExpressLRS (UART2 / Serial2) :
    TX du recepteur -> GPIO 16 (RX2 de l'ESP32)
    RX du recepteur -> GPIO 17 (TX2 de l'ESP32, optionnel)
    5V / GND        -> 5V / GND

  Commandes Mode Christ (identiques a software/simulation/commande.py) :
    SE (CH5) = 0 -> Mode ROUES
      - Manche Droit Y (CH2)  : avancer / reculer
      - Manche Droit X (CH1)  : glisser (transiter) gauche / droite
      - Manche Gauche X (CH4) : tourner sur place gauche / droite
      - Droit Y + Droit X     : diagonales
    SE (CH5) = 1 -> Mode BRAS (reserve pour plus tard, les roues s'arretent)
      - Manche Gauche Y (CH3) : elevateur (levage)
      - Manche Droit Y (CH2)  : extension (sortie)
      - SC (CH8)              : poignet (-90 / 0 / +90 deg)
      - S1 (CH10)             : pince

  Securites (identiques a la simulation) :
    - Perte de signal radio (> 500 ms sans trame) -> arret immediat.
    - Retour au neutre obligatoire au demarrage, a la reprise du signal ou au
      changement de mode (SE) avant de relancer les moteurs.
*/

#include <Arduino.h>
#include <math.h>
#include "esp_timer.h"

#include "Crsf.h"

// ============================================================================
//  1. CONFIGURATION MATERIELLE
// ============================================================================

// ---------- Recepteur ELRS (UART2) ----------
const int RX2_PIN = 16;  // relie au TX du recepteur ELRS
const int TX2_PIN = 17;  // relie au RX du recepteur ELRS (optionnel)

const uint32_t DELAI_RADIO_MS = 500;  // sans trame depuis ce temps -> ARRET

// ---------- Broches moteurs DRV8825 ----------
const int STEP_PIN = 22;
//                      M1  M2  M3  M4
const int DIR_PIN[4] = {23, 21, 19, 18};
const int ENA_PIN[4] = {25, 26, 27, 33};  // LOW = alimente, HIGH = libre

// Numero du moteur (0 = M1 ... 3 = M4) a chaque position :
const int AV_G = 0;  // avant gauche
const int AV_D = 1;  // avant droite
const int AR_G = 2;  // arriere gauche
const int AR_D = 3;  // arriere droite

// Mets true si la roue tourne a l'envers
const bool INVERSE[4] = {false, false, false, false};

const int   MICROPAS     = 1;      // 1, 2, 4, 8, 16 ou 32 selon MS1/MS2/MS3
const float PAS_PAR_TOUR = 200.0f * MICROPAS;
const float RPM_MIN      = 10.0f;  // aussi la vitesse de depart de la rampe
const float RPM_MAX      = 200.0f;
const float ACCEL_RPM_S  = 200.0f; // acceleration en tr/min par seconde

// ---------- Reglages manches (Mode Christ, repris de config.toml) ----------
const float ZONE_MORTE      = 0.08f;  // 8 % autour du centre
const float SEUIL_DIAGONALE = 0.45f;  // ratio min entre X et Y pour activer une diagonale

// ============================================================================
//  2. MAPPAGE DES CANAUX T8L (repris de software/simulation/config.toml)
// ============================================================================

struct Voie {
  uint8_t canal;  // numero de canal 1..16
  float mini;     // us au repos / gauche / bas / pos 1
  float centre;   // us au centre
  float maxi;     // us a l'autre bout (mini > maxi = canal inverse)

  float lireUs(const uint16_t *canauxCrsf) const {
    return crsfVersUs(canauxCrsf[canal - 1]);
  }

  // De -1.0 a +1.0, 0 au centre
  float axe(const uint16_t *canauxCrsf) const {
    float us = lireUs(canauxCrsf);
    float bout = ((us - centre) * (maxi - centre) > 0.0f) ? maxi : mini;
    float signe = (bout == maxi) ? 1.0f : -1.0f;
    float val = (us - centre) / (bout - centre);
    if (val > 1.0f) val = 1.0f;
    if (val < 0.0f) val = 0.0f;
    return signe * val;
  }

  // De 0.0 a 1.0, d'un bout a l'autre
  float course(const uint16_t *canauxCrsf) const {
    float us = lireUs(canauxCrsf);
    float c = (us - mini) / (maxi - mini);
    return constrain(c, 0.0f, 1.0f);
  }

  // 0, 1 ou 2 pour un interrupteur 3 positions (ex. SC)
  int position(const uint16_t *canauxCrsf) const {
    int p = (int)(course(canauxCrsf) * 3.0f);
    return (p > 2) ? 2 : p;
  }

  bool actif(const uint16_t *canauxCrsf) const {
    return course(canauxCrsf) > 0.5f;
  }
};

// Plages mesurees sur la RadioMaster T8L de l'equipe (config.toml)
const Voie VOIE_DROIT_H  = { 1,  988, 1500, 2012 };  // CH1 : glisser G/D
const Voie VOIE_DROIT_V  = { 2,  991, 1500, 2009 };  // CH2 : avancer/reculer (ou extension bras)
const Voie VOIE_GAUCHE_V = { 3,  988, 1500, 2012 };  // CH3 : elevateur bras
const Voie VOIE_GAUCHE_H = { 4,  990, 1500, 2010 };  // CH4 : tourner G/D
const Voie VOIE_SE       = { 5, 2000, 1500,  999 };  // CH5 : 0 = Roues, 1 = Bras (inverse)
const Voie VOIE_SC       = { 8, 1000, 1500, 2000 };  // CH8 : poignet (-90 / 0 / +90)
const Voie VOIE_S1       = {10, 1000, 1500, 2000 };  // CH10 : pince

float appliquerZoneMorte(float course) {
  float depassement = fabsf(course) - ZONE_MORTE;
  if (depassement <= 0.0f) return 0.0f;
  float amplitude = depassement / (1.0f - ZONE_MORTE);
  return (course >= 0.0f) ? amplitude : -amplitude;
}

// ============================================================================
//  3. CONTROLE DES ROUES (timer materiel en arriere-plan)
// ============================================================================

// ---------- Etat partage avec le timer ----------
portMUX_TYPE verrou = portMUX_INITIALIZER_UNLOCKED;
int   sensVoulu[4] = {0, 0, 0, 0};  // 1 = avant, -1 = arriere, 0 = ENA coupe
float vitesse = 60.0f;              // tr/min

// ---------- Utilise seulement par le timer ----------
int     sensActuel[4] = {0, 0, 0, 0};
float   rpm = 0.0f;
int64_t dernierAppel = 0;
esp_timer_handle_t timerMoteurs;

void setVitesse(float v) {
  v = constrain(v, RPM_MIN, RPM_MAX);
  portENTER_CRITICAL(&verrou);
  vitesse = v;
  portEXIT_CRITICAL(&verrou);
}

// Pour chaque roue : 1 = avant, -1 = arriere, 0 = ENA coupe
void setRoues(int avg, int avd, int arg, int ard) {
  portENTER_CRITICAL(&verrou);
  sensVoulu[AV_G] = avg;
  sensVoulu[AV_D] = avd;
  sensVoulu[AR_G] = arg;
  sensVoulu[AR_D] = ard;
  portEXIT_CRITICAL(&verrou);
}

void avancer()                { setRoues( 1,  1,  1,  1); }
void reculer()                { setRoues(-1, -1, -1, -1); }
void tournerGauche()          { setRoues(-1,  1, -1,  1); }
void tournerDroite()          { setRoues( 1, -1,  1, -1); }
void glisserGauche()          { setRoues(-1,  1,  1, -1); }
void glisserDroite()          { setRoues( 1, -1, -1,  1); }
void diagonaleGauche()        { setRoues( 0,  1,  1,  0); }
void diagonaleDroite()        { setRoues( 1,  0,  0,  1); }
void diagonaleArriereGauche() { setRoues(-1,  0,  0, -1); }
void diagonaleArriereDroite() { setRoues( 0, -1, -1,  0); }
void courbeGauche()           { setRoues( 0,  1,  0,  1); }
void courbeDroite()           { setRoues( 1,  0,  1,  0); }
void arreter()                { setRoues( 0,  0,  0,  0); }

void gererMoteurs(void *) {
  int64_t maintenant = esp_timer_get_time();
  float dt = (maintenant - dernierAppel) / 1000000.0f;
  dernierAppel = maintenant;

  int voulu[4];
  portENTER_CRITICAL(&verrou);
  for (int i = 0; i < 4; i++) voulu[i] = sensVoulu[i];
  float cible = vitesse;
  portEXIT_CRITICAL(&verrou);

  bool changement = false;
  bool actif = false;
  for (int i = 0; i < 4; i++) {
    if (voulu[i] != sensActuel[i]) changement = true;
    if (sensActuel[i] != 0) actif = true;
  }

  if (changement) {
    // On ralentit avant de changer les DIR et les ENA
    rpm -= ACCEL_RPM_S * dt;
    if (rpm <= RPM_MIN) {
      actif = false;
      for (int i = 0; i < 4; i++) {
        sensActuel[i] = voulu[i];
        if (voulu[i] != 0) {
          actif = true;
          digitalWrite(DIR_PIN[i], ((voulu[i] > 0) != INVERSE[i]) ? HIGH : LOW);
        }
        digitalWrite(ENA_PIN[i], (voulu[i] != 0) ? LOW : HIGH);
      }
      rpm = actif ? RPM_MIN : 0.0f;
      esp_timer_start_once(timerMoteurs, 2000);  // laisse le courant s'etablir
      return;
    }
  } else if (actif) {
    if (rpm < cible) rpm = min(rpm + ACCEL_RPM_S * dt, cible);
    else             rpm = max(rpm - ACCEL_RPM_S * dt, cible);
  }

  if (!actif) {
    esp_timer_start_once(timerMoteurs, 5000);
    return;
  }

  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(3);
  digitalWrite(STEP_PIN, LOW);

  int64_t ecoule = esp_timer_get_time() - maintenant;
  int64_t reste  = (int64_t)(60000000.0f / (rpm * PAS_PAR_TOUR)) - ecoule;
  if (reste < 50) reste = 50;
  esp_timer_start_once(timerMoteurs, (uint64_t)reste);
}

void initMoteurs() {
  pinMode(STEP_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);
  for (int i = 0; i < 4; i++) {
    pinMode(ENA_PIN[i], OUTPUT);
    digitalWrite(ENA_PIN[i], HIGH);  // moteurs coupes au demarrage
    pinMode(DIR_PIN[i], OUTPUT);
    digitalWrite(DIR_PIN[i], LOW);
  }

  esp_timer_create_args_t config = {};
  config.callback = &gererMoteurs;
  config.name = "moteurs";
  esp_timer_create(&config, &timerMoteurs);
  dernierAppel = esp_timer_get_time();
  esp_timer_start_once(timerMoteurs, 5000);
}

// Applique les consignes du Mode Christ aux 4 roues mecanum (STEP commun).
// Retourne le nom de l'action pour le moniteur serie.
const char *appliquerCommandeRoues(float avance, float lateral, float rotation) {
  float aAv  = fabsf(avance);
  float aLat = fabsf(lateral);
  float aRot = fabsf(rotation);

  float amplitude = max(aAv, max(aLat, aRot));
  if (amplitude <= 0.0f) {
    arreter();
    return "Arret";
  }

  // Vitesse proportionnelle a l'inclinaison du manche
  setVitesse(RPM_MIN + amplitude * (RPM_MAX - RPM_MIN));

  // Priorite a la rotation sur place si le manche gauche X est dominant
  if (aRot > aAv && aRot > aLat) {
    if (rotation > 0.0f) { tournerDroite(); return "Tourner droite"; }
    else                 { tournerGauche(); return "Tourner gauche"; }
  }

  // Diagonales si avance et lateral sont tous les deux bien engages
  float maxTrans = max(aAv, aLat);
  if (aAv >= SEUIL_DIAGONALE * maxTrans && aLat >= SEUIL_DIAGONALE * maxTrans) {
    if (avance > 0.0f && lateral > 0.0f) { diagonaleDroite();        return "Diag avant-droite"; }
    if (avance > 0.0f && lateral < 0.0f) { diagonaleGauche();        return "Diag avant-gauche"; }
    if (avance < 0.0f && lateral > 0.0f) { diagonaleArriereDroite(); return "Diag arriere-droite"; }
    else                                 { diagonaleArriereGauche(); return "Diag arriere-gauche"; }
  }

  // Deplacement principal : avant/arriere ou glissement lateral
  if (aAv >= aLat) {
    if (avance > 0.0f) { avancer(); return "Avancer"; }
    else               { reculer(); return "Reculer"; }
  } else {
    if (lateral > 0.0f) { glisserDroite(); return "Glisser droite"; }
    else                { glisserGauche(); return "Glisser gauche"; }
  }
}

// ============================================================================
//  4. EMPLACEMENT RESERVE POUR LE BRAS (a completer plus tard)
// ============================================================================

void initBras() {
  // TODO : initialiser ici les broches / servos / moteurs du bras et de la pince
}

void arreterBras() {
  // TODO : couper ou maintenir en position les actionneurs du bras en securite
}

// levage     : Manche Gauche Y (CH3), -1.0 a +1.0
// extension  : Manche Droit Y  (CH2), -1.0 a +1.0
// poignetPos : SC (CH8), 0 (-90 deg), 1 (0 deg), 2 (+90 deg)
// pince      : S1 (CH10), 0.0 (fermee) a 1.0 (ouverte)
void gererBras(float levage, float extension, int poignetPos, float pince) {
  // TODO : piloter l'elevateur, l'extension, le poignet et la pince.
  (void)levage;
  (void)extension;
  (void)poignetPos;
  (void)pince;
}

// ============================================================================
//  5. LOGIQUE MODE CHRIST & RECEPTION RADIO (CRSF sur RX2)
// ============================================================================

enum ModeRobot { MODE_ARRET, MODE_ROUES, MODE_BRAS };

DecodeurCrsf crsf;
bool dejaRecu = false;
uint32_t derniersCanauxMs = 0;

ModeRobot modeActuel = MODE_ARRET;
bool neutreAttendu = true;
const char *derniereAction = "Arret";

const char *nomMode(int m) {
  switch (m) {
    case MODE_ROUES: return "ROUES";
    case MODE_BRAS:  return "BRAS";
    default:         return "ARRET";
  }
}

void lireRadio() {
  while (Serial2.available()) {
    if (crsf.ajouter((uint8_t)Serial2.read()) == DecodeurCrsf::Evenement::Canaux) {
      dejaRecu = true;
      derniersCanauxMs = millis();
    }
  }
}

void mettreAJourRobot() {
  const uint32_t maintenant = millis();
  const bool signal = dejaRecu && (maintenant - derniersCanauxMs <= DELAI_RADIO_MS);

  ModeRobot nouveauMode = MODE_ARRET;
  if (signal) {
    nouveauMode = VOIE_SE.actif(crsf.canaux) ? MODE_BRAS : MODE_ROUES;
  }

  // Changement de mode ou perte de signal -> arret + attente du neutre
  if (nouveauMode != modeActuel) {
    modeActuel = nouveauMode;
    neutreAttendu = true;
    arreter();
    arreterBras();
    derniereAction = "Arret (changement mode)";
  }

  if (!signal) {
    arreter();
    arreterBras();
    derniereAction = "Arret (pas de signal)";
    return;
  }

  // Lecture des 4 manches avec zone morte
  float droitV  = appliquerZoneMorte(VOIE_DROIT_V.axe(crsf.canaux));
  float droitH  = appliquerZoneMorte(VOIE_DROIT_H.axe(crsf.canaux));
  float gaucheV = appliquerZoneMorte(VOIE_GAUCHE_V.axe(crsf.canaux));
  float gaucheH = appliquerZoneMorte(VOIE_GAUCHE_H.axe(crsf.canaux));

  // Regle de securite : tous les manches doivent passer par le neutre apres un changement de mode
  if (droitV == 0.0f && droitH == 0.0f && gaucheV == 0.0f && gaucheH == 0.0f) {
    neutreAttendu = false;
  }

  if (neutreAttendu) {
    arreter();
    arreterBras();
    derniereAction = "Attente neutre";
    return;
  }

  if (modeActuel == MODE_ROUES) {
    arreterBras();
    // Mode Christ - Roues : Droit Y avance, Droit X glisse, Gauche X tourne
    derniereAction = appliquerCommandeRoues(droitV, droitH, gaucheH);
  } else if (modeActuel == MODE_BRAS) {
    arreter();
    derniereAction = "Mode bras (roues a l'arret)";

    gererBras(gaucheV, droitV, VOIE_SC.position(crsf.canaux), VOIE_S1.course(crsf.canaux));
  }
}

void afficherEtat() {
  static uint32_t dernierAffichageMs = 0;
  const uint32_t maintenant = millis();
  if (maintenant - dernierAffichageMs < 250) return;
  dernierAffichageMs = maintenant;

  const bool signal = dejaRecu && (maintenant - derniersCanauxMs <= DELAI_RADIO_MS);
  Serial.print("[");
  Serial.print(nomMode(modeActuel));
  Serial.print("] ");

  if (!signal) {
    Serial.println("Signal radio PERDU (verifie RX2=GPIO16 et CRSF_BAUD)");
    return;
  }

  Serial.print(derniereAction);
  Serial.print(" | RPM: ");
  Serial.print((int)vitesse);
  Serial.print(" | DY:");
  Serial.print(appliquerZoneMorte(VOIE_DROIT_V.axe(crsf.canaux)), 2);
  Serial.print(" DX:");
  Serial.print(appliquerZoneMorte(VOIE_DROIT_H.axe(crsf.canaux)), 2);
  Serial.print(" GX:");
  Serial.print(appliquerZoneMorte(VOIE_GAUCHE_H.axe(crsf.canaux)), 2);
  Serial.print(" | LQ:");
  Serial.print(crsf.lien.qualite);
  Serial.print("% RSSI:");
  Serial.println(crsf.lien.rssiDbm);
}

// ============================================================================
//  6. PROGRAMME PRINCIPAL
// ============================================================================

void setup() {
  Serial.begin(115200);

  // Recepteur ELRS sur Serial2 (RX2 = GPIO 16, TX2 = GPIO 17)
  Serial2.setRxBufferSize(1024);
  Serial2.begin(CRSF_BAUD, SERIAL_8N1, RX2_PIN, TX2_PIN);

  initMoteurs();
  initBras();

  Serial.println("Pret : Test roues mecanum + RadioMaster T8L (Mode Christ sur RX2)");
}

void loop() {
  lireRadio();
  mettreAJourRobot();
  afficherEtat();
}
