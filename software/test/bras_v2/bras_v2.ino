/*
  Test des 2 servos du bras, commandes separement
  EN COURS, PAS PRET : ne pas copier dans software/main (voir README.md)
  Arduino Uno + DS3235SG (servo 1, base) + DS3218 20 kg (servo 2)

  Cablage :
    Signal servo 1 -> broche 7
    Signal servo 2 -> broche 8
    V+ servos      -> alimentation externe (PAS le 5V de l'Arduino)
    GND servos     -> GND alimentation ET GND Arduino (masse commune)

  Moniteur serie : 115200 bauds. Une lettre par commande :
    1 : choisir le servo 1 (et l'activer s'il ne l'est pas)
    2 : choisir le servo 2 (pareil)
        A l'activation, il va a sa position de depart A PLEINE VITESSE.
    u : monter d'un cran      (servo choisi)
    d : descendre d'un cran   (servo choisi)
    c : position de depart    (servo choisi)
    t : test : limite haute, limite basse, depart (servo choisi)
    b : enregistrer la position actuelle comme position BASSE (servo choisi)
    s : arret, les deux servos gardent leur position
    x : couper les deux signaux (le bras peut tomber !)

  Hauteur affichee : 0 deg = position basse, et elle AUGMENTE en montant.

  Rien ne bouge tant que '1' ou '2' n'est pas envoye.
*/

#include <Arduino.h>
#include <Servo.h>

// ---------- Configuration ----------
const int PULSE_MIN_US = 500;        // impulsion a 0 deg
const int PULSE_MAX_US = 2500;       // impulsion a COURSE_DEG
const float COURSE_DEG = 270.0f;     // echelle des angles ci-dessous

const float CRAN_DEG = 5.0f;
const float VITESSE_DEG_S = 30.0f;
const unsigned long PERIODE_MS = 20; // une consigne par trame servo (50 Hz)
const float PAS_DEG = VITESSE_DEG_S * PERIODE_MS / 1000.0f;

struct Axe {
  int broche;
  float haut;   // limite en montant
  float bas;    // limite en descendant
  float depart; // position a l'activation
  bool basRegle; // false = position basse a enregistrer avec 'b'
  Servo servo;
  float angle;  // consigne actuelle (pas une mesure)
  float cible;
  int etapeTest; // -1 = pas de test en cours
};

Axe axes[2] = {
    // Servo 1 : l'angle DIMINUE quand le bras monte.
    {7, 125.0f, 205.0f, 135.0f, true, Servo(), 135.0f, 135.0f, -1},
    // Servo 2 (coude) : l'angle AUGMENTE en montant. Il part replie vers le bas.
    // Valable seulement si le palonnier est monte bras replie, servo a 55 deg.
    // Droit vers 205 deg (estime sur photo), limite haute 10 deg plus loin.
    {8, 215.0f, 55.0f, 55.0f, true, Servo(), 55.0f, 55.0f, -1},
};

int choisi = 0; // axe commande par u, d, c et t
unsigned long dernierPas = 0;

void ecrire(Axe &a) {
  a.servo.writeMicroseconds(
      PULSE_MIN_US + (int)((PULSE_MAX_US - PULSE_MIN_US) * a.angle / COURSE_DEG + 0.5f));
}

void allerA(Axe &a, float angle) {
  a.cible = constrain(angle, min(a.haut, a.bas), max(a.haut, a.bas));
  Serial.print(F("Servo "));
  Serial.print((int)(&a - axes) + 1);
  if (a.basRegle) {
    Serial.print(F(" -> hauteur "));
    Serial.print(fabs(a.bas - a.cible), 1);
  } else {
    Serial.print(F(" -> bas non regle"));
  }
  Serial.print(F(" (angle servo "));
  Serial.print(a.cible, 1);
  Serial.println(F(")"));
}

void choisir(int i) {
  choisi = i;
  Axe &a = axes[i];
  if (a.servo.attached()) {
    Serial.print(F("Choisi : servo "));
    Serial.println(i + 1);
    return;
  }
  a.angle = a.depart;
  a.etapeTest = -1;
  a.servo.attach(a.broche, PULSE_MIN_US, PULSE_MAX_US);
  ecrire(a);
  allerA(a, a.depart);
}

// La position actuelle devient la limite basse, donc la hauteur 0.
void enregistrerBas(Axe &a) {
  const bool monteEnDiminuant = a.haut < a.bas;
  const float course = monteEnDiminuant ? a.angle - a.haut : a.haut - a.angle;
  if (course < CRAN_DEG) {
    Serial.println(F("Refuse : trop proche de la limite haute"));
    return;
  }
  a.bas = a.cible = a.angle;
  a.depart = constrain(a.depart, min(a.haut, a.bas), max(a.haut, a.bas));
  a.basRegle = true;
  Serial.print(F("Position basse enregistree : angle servo "));
  Serial.println(a.bas, 1);
}

void afficherAide() {
  Serial.println(F("1/2=choisir servo  u=monter  d=descendre  c=depart  t=test  b=enregistrer bas  s=arret  x=couper"));
}

// Haut, bas, puis depart. Passe a l'etape suivante une fois la cible atteinte.
void avancerTest(Axe &a) {
  if (a.etapeTest < 0 || a.angle != a.cible) return;
  switch (a.etapeTest++) {
    case 0: allerA(a, a.haut); break;
    case 1: allerA(a, a.bas); break;
    case 2: allerA(a, a.depart); break;
    default:
      a.etapeTest = -1;
      Serial.println(F("Test termine"));
  }
}

void traiterCommande(char c) {
  if (c == '\n' || c == '\r' || c == ' ') return;

  if (c == '1' || c == '2') {
    choisir(c - '1');
    return;
  }
  if (c == 's' || c == 'x') {
    for (Axe &a : axes) {
      a.etapeTest = -1;
      a.cible = a.angle;
      if (c == 'x') a.servo.detach();
    }
    Serial.println(c == 'x' ? F("Signaux coupes") : F("Arret"));
    return;
  }
  if (c != 'u' && c != 'd' && c != 'c' && c != 't' && c != 'b') {
    afficherAide();
    return;
  }

  Axe &a = axes[choisi];
  if (!a.servo.attached()) {
    Serial.println(F("Servo inactif : envoyer '1' ou '2' d'abord"));
    return;
  }

  const float versHaut = (a.haut > a.bas) ? CRAN_DEG : -CRAN_DEG;
  a.etapeTest = -1; // toute commande manuelle annule le test
  switch (c) {
    case 'u': allerA(a, a.cible + versHaut); break;
    case 'd': allerA(a, a.cible - versHaut); break;
    case 'c': allerA(a, a.depart); break;
    case 'b': enregistrerBas(a); break;
    case 't':
      if (!a.basRegle) {
        Serial.println(F("Refuse : enregistrer d'abord la position basse avec 'b'"));
        break;
      }
      a.cible = a.angle;
      a.etapeTest = 0;
      break;
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("Test des servos du bras, broches 7 et 8"));
  afficherAide();
}

void loop() {
  if (Serial.available()) traiterCommande(Serial.read());

  if (millis() - dernierPas < PERIODE_MS) return;
  dernierPas = millis();

  for (Axe &a : axes) {
    if (!a.servo.attached()) continue;
    avancerTest(a);
    // Rampe : la consigne avance a vitesse limitee vers la cible.
    if (fabs(a.cible - a.angle) <= PAS_DEG) a.angle = a.cible;
    else a.angle += (a.cible > a.angle) ? PAS_DEG : -PAS_DEG;
    ecrire(a);
  }
}
