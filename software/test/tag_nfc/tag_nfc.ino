
/*
 * Projet : Identification NFC avec LED
 * Module : PN532 V3
 * Carte  : Arduino Mega 2560
 * Mode   : HSU / UART (115200 bauds)
 *
 * ========== BRANCHEMENTS ==========
 *
 * PN532       Arduino Mega
 * VCC      -> 5V (si compatible)
 * GND      -> GND
 * TXD      -> RX3 (Pin 15)
 * RXD      -> TX3 (Pin 14)
 *
 * Switch 1 : OFF
 * Switch 2 : OFF
 *
 * LED rouge -> Pin 22 + resistance 330 ohms
 * LED verte -> Pin 23 + resistance 330 ohms
 * LED bleue -> Pin 24 + resistance 330 ohms
 *
 * Cathodes des LED -> GND
 *
 * ========== CARTES NFC ==========
 *
 * Rouge : 04:21:37:00:CD:2A:81
 * Vert  : 04:24:D8:0F:CC:2A:81
 * Bleu  : 04:3A:94:00:CD:2A:81
 */

#include <PN532_HSU.h>
#include <PN532.h>
#include <string.h>

// Communication HSU
PN532_HSU pn532hsu(Serial3);
PN532 nfc(pn532hsu);

// Broches des LED
const uint8_t LED_ROUGE = 22;
const uint8_t LED_VERTE = 23;
const uint8_t LED_BLEUE = 24;

// UID des cartes autorisees
const uint8_t UID_ROUGE[] = {
    0x04, 0x21, 0x37, 0x00, 0xCD, 0x2A, 0x81
};

const uint8_t UID_VERT[] = {
    0x04, 0x24, 0xD8, 0x0F, 0xCC, 0x2A, 0x81
};

const uint8_t UID_BLEU[] = {
    0x04, 0x3A, 0x94, 0x00, 0xCD, 0x2A, 0x81
};

// Eteindre toutes les LED
void eteindreLED() {
    digitalWrite(LED_ROUGE, LOW);
    digitalWrite(LED_VERTE, LOW);
    digitalWrite(LED_BLEUE, LOW);
}

// Allumer uniquement la LED selectionnee
void allumerLED(uint8_t pin) {
    eteindreLED();
    digitalWrite(pin, HIGH);
}

// Comparer deux UID
bool comparerUID(const uint8_t* uid,
                 uint8_t longueur,
                 const uint8_t* reference) {

    return longueur == 7 &&
           memcmp(uid, reference, 7) == 0;
}

// Afficher un UID en hexadecimal
void afficherUID(const uint8_t* uid,
                 uint8_t longueur) {

    for (uint8_t i = 0; i < longueur; i++) {

        if (uid[i] < 0x10) {
            Serial.print("0");
        }

        Serial.print(uid[i], HEX);

        if (i < longueur - 1) {
            Serial.print(":");
        }
    }

    Serial.println();
}

void setup() {

    Serial.begin(115200);
    Serial3.begin(115200);

    pinMode(LED_ROUGE, OUTPUT);
    pinMode(LED_VERTE, OUTPUT);
    pinMode(LED_BLEUE, OUTPUT);

    eteindreLED();

    Serial.println("=== Lecteur NFC HSU ===");

    nfc.begin();

    uint32_t version = nfc.getFirmwareVersion();

    if (!version) {
        Serial.println("Erreur : PN532 introuvable !");

        while (true) {
            delay(1000);
        }
    }

    Serial.print("Module detecte : PN5");
    Serial.println((version >> 24) & 0xFF, HEX);

    Serial.print("Firmware : ");
    Serial.print((version >> 16) & 0xFF);
    Serial.print(".");
    Serial.println((version >> 8) & 0xFF);

    nfc.SAMConfig();

    // Test des trois LED au demarrage
    allumerLED(LED_ROUGE);
    delay(300);

    allumerLED(LED_VERTE);
    delay(300);

    allumerLED(LED_BLEUE);
    delay(300);

    eteindreLED();

    Serial.println("Systeme pret !");
    Serial.println("Approchez une carte NFC...");
}

void loop() {

    uint8_t uid[10] = {0};
    uint8_t uidLength = 0;

    unsigned long debut = micros();

    bool success = nfc.readPassiveTargetID(
        PN532_MIFARE_ISO14443A,
        uid,
        &uidLength,
        1000
    );

    unsigned long duree = micros() - debut;

    if (!success) {
        return;
    }

    Serial.println("\n------------------------");
    Serial.print("UID : ");
    afficherUID(uid, uidLength);

    Serial.print("Temps de detection : ");
    Serial.print(duree / 1000.0, 3);
    Serial.println(" ms");

    if (comparerUID(uid, uidLength, UID_ROUGE)) {

        allumerLED(LED_ROUGE);
        Serial.println("Carte ROUGE reconnue");

    } else if (comparerUID(uid, uidLength, UID_VERT)) {

        allumerLED(LED_VERTE);
        Serial.println("Carte VERTE reconnue");

    } else if (comparerUID(uid, uidLength, UID_BLEU)) {

        allumerLED(LED_BLEUE);
        Serial.println("Carte BLEUE reconnue");

    } else {

        eteindreLED();
        Serial.println("Carte inconnue !");
    }

    delay(200);
}
