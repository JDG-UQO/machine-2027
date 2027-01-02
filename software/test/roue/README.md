# Test des roues mecanum

ESP32 DevKit V1, récepteur ExpressLRS (CRSF sur GPIO 16) et 4 drivers DRV8825.
Mappage testé sur le robot : avancer, reculer, tourner et glisser vont dans le bon sens.

## Mappage des moteurs

| Moteur | DIR | ENA | Nom dans le code | Position réelle (déduite des tests) | DIR pour faire avancer la roue |
|---|---|---|---|---|---|
| M1 | 23 | 25 | `AV_G` | arrière gauche | LOW |
| M2 | 21 | 26 | `AV_D` | avant gauche | LOW |
| M3 | 19 | 27 | `AR_G` | avant droite | HIGH |
| M4 | 18 | 33 | `AR_D` | arrière droite | HIGH |

STEP est commun aux 4 drivers : GPIO 22. ENA est actif à LOW.

**Attention :** les noms `AV_G`, `AV_D` et `AR_G` ne correspondent pas à la position réelle des roues.
Les valeurs de `setRoues()` compensent déjà cet écart, ainsi que l'inversion du côté gauche.
Il ne faut donc pas changer `AV_G`...`AR_D` ou `INVERSE` sans changer aussi les fonctions ci-dessous.

| Fonction | M1 | M2 | M3 | M4 |
|---|---|---|---|---|
| `avancer()` | -1 | -1 | 1 | 1 |
| `reculer()` | 1 | 1 | -1 | -1 |
| `tournerGauche()` | 1 | 1 | 1 | 1 |
| `tournerDroite()` | -1 | -1 | -1 | -1 |
| `glisserGauche()` | -1 | 1 | 1 | -1 |
| `glisserDroite()` | 1 | -1 | -1 | 1 |
| `arreter()` | 0 | 0 | 0 | 0 |

`1` = DIR à HIGH, `-1` = DIR à LOW, `0` = driver coupé (roue libre).

## Fonctionnement de `avancer()`

1. Le manche droit est poussé vers l'avant (CH2).
2. `appliquerCommandeRoues()` règle la vitesse selon l'inclinaison, de 10 à 200 tr/min (`setVitesse()`), puis appelle `avancer()`.
3. `avancer()` appelle `setRoues(-1, -1, 1, 1)`, qui enregistre seulement le sens voulu dans `sensVoulu[]`.
4. Le timer lit cette consigne, règle les broches DIR et ENA, puis envoie les pas.

`avancer()` ne fait donc pas tourner les moteurs directement. La rappeler avec la même consigne n'a aucun effet.

## Le timer (`gererMoteurs()`)

Un moteur pas à pas avance d'un pas à chaque impulsion sur STEP.
Le timer envoie ces impulsions en arrière-plan, pour que la radio et l'affichage série ne dérèglent pas leur rythme.

À chaque réveil, il fait une seule de ces actions :

| Situation | Action | Prochain réveil |
|---|---|---|
| Robot arrêté | rien | 5 ms |
| Sens inchangé | ajuste la vitesse et fait un pas | 1,5 ms à 200 tr/min, 30 ms à 10 tr/min |
| Sens différent, vitesse au-dessus de 10 tr/min | ralentit et fait un pas | de plus en plus tard |
| Sens différent, vitesse à 10 tr/min ou moins | change DIR et ENA | 2 ms |

Il programme lui-même son prochain réveil avec `esp_timer_start_once()`. C'est ce délai qui fixe la vitesse.

- **Rampe :** la vitesse change de 200 tr/min par seconde (`ACCEL_RPM_S`), pour éviter de sauter des pas. Un arrêt depuis 200 tr/min prend environ 1 s.
- **STEP commun :** toutes les roues actives tournent à la même vitesse.

## Si rien ne bouge

Le moniteur série (115200 bauds) affiche l'état :

- **« Arret (SE = 1) »** : remettre l'interrupteur SE sur 0.
- **« Attente neutre »** : centrer le manche droit, et le manche gauche de gauche à droite. C'est obligatoire
  après un démarrage, une perte de signal ou un changement de SE. Le manche gauche en hauteur (CH3) n'est
  pas utilisé : sa position ne compte pas.
