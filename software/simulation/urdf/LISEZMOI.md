# Modèle du chariot

[`chariot.py`](../chariot.py) construit `chariot.urdf` à partir des 13 STL de [`modeles/Chariot_simplifie_impression.zip`](../modeles/Chariot_simplifie_impression.zip). Pour changer une pièce, remplacer son STL dans le ZIP sans changer son nom : tout est refait au lancement suivant. Les URDF et les dossiers `meshes_*` sont des fichiers générés, que git ignore.

## Repère

L'origine est au pied du mât, x vers l'avant, y vers la gauche, z vers le haut. Les cotes de `chariot.py` sont en millimètres, l'URDF est en mètres.

## Articulations

| Mouvement | Servo | Articulation | Course |
|---|---|---|---|
| Levage | DS3235SG | `levage`, suivant z | 0 à 200 mm |
| Sortie de la pince | DS3218 | `sortie`, suivant x | 0 à 80 mm |
| Poignet | MG90S | `poignet`, autour de x | −90° à +90° |
| Pince | MG90S | `machoire_gauche` et `machoire_droite`, suivant y | 3 à 95 mm d'ouverture |

Quatre articulations suivent les autres, pour l'affichage :

- **`pignon_levage`** : 88 dents, 44 mm de levage par radian. Les 200 mm demandent 260° sur les 270° du servo.
- **`pignon_pince`** : 32 dents, 32 mm d'ouverture par radian, 164,7° pour toute la course.
- **`manivelle` et `tringle`** : 40 et 70 mm entre axes, dans l'alignement du servo. La distance va de 30 à 110 mm, soit exactement les 80 mm de sortie pour 180° de rotation.

## Ce qui est estimé

- La position des pièces non imprimées est relevée sur une image de la CAO, à 2 mm près environ. Un export GLB ou STEP de l'assemblage donnerait les valeurs exactes.
- Les masses, les efforts et les formes de collision sont approximatifs.
- Ce modèle sert à s'entraîner et à vérifier des portées. Il ne valide pas la fabrication.
