# Bras v2 : bras articulé (ancien design, « B1 »)

**En cours, pas prêt.** Ne rien copier dans `software/main` pour l'instant.

![Assemblage du bras articulé, tendu puis replié](img/assemblage.png)

Le bras se plie comme un bras humain : épaule, coude, poignet, puis pince.

| Articulation | Servo | État |
|---|---|---|
| Épaule (servo 1) | DS3235SG, broche 7 | commandée par `bras_v2.ino` |
| Coude (servo 2) | DS3218, broche 8 | commandé par `bras_v2.ino` |
| Poignet, tangage | DS3218 | monté, pas encore commandé |
| Poignet, rotation | MG90S | pas encore monté |
| Pince | MG90S | pas encore montée |

Longueur entre les axes : 160 mm (épaule à coude) et 150 mm (coude à poignet). Plaque de fixation : 90 × 90 mm.

## Lancer le test

Arduino Uno, bibliothèque `Servo`, moniteur série à 115200 bauds. Le câblage et les commandes sont au début de `bras_v2.ino`.

**Attention :** à l'envoi de `1` ou `2`, le servo choisi rejoint sa position de départ à pleine vitesse.

## Volume de départ

Le robot doit entrer dans un **quart de cylindre** de 12 po de rayon et 12 po de haut (cahier du défi, p. 23).
Hauteurs calculées avec le modèle 3D, sans les fils, les vis ni le lecteur NFC :

| Position | Hauteur du bras | Dessus de la base au maximum à |
|---|---|---|
| Départ du code (montant vertical, coude plié à environ 150°), sans pince | 226 mm | 78 mm |
| Meilleur repli trouvé (montant penché de 35° vers l'avant, coude plié à 145°), avec pince | 203 mm | 101 mm |

- Une base carrée pleine peut faire **215 mm de côté au maximum**. Une base de 12 × 12 po n'entre pas : sa diagonale fait 431 mm.
- Le code ne place pas encore le bras dans le meilleur repli.
- **À confirmer :** longueur, largeur et hauteur de la vraie base.
