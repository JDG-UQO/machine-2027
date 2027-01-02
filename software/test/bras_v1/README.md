# Bras v1 : chariot élévateur

**Pas encore de code.** Ce dossier recevra le code de test du bras utilisé dans la [simulation](../../simulation/README.md).

![Le chariot élévateur dans le simulateur](../../simulation/docs/simulateur.jpg)

La pince monte et descend le long d'un mât vertical, sans épaule ni coude.

| Mouvement | Servo | Course |
|---|---|---|
| Levage, par pignon et crémaillère | DS3235SG | 0 à 200 mm |
| Sortie de la pince, par manivelle et tringle | DS3218 | 0 à 80 mm |
| Poignet | MG90S | −90° à +90° |
| Pince | MG90S | 3 à 95 mm d'ouverture |

- Détails du modèle : [`simulation/urdf/LISEZMOI.md`](../../simulation/urdf/LISEZMOI.md)
- Pièces à imprimer : [`simulation/modeles/`](../../simulation/modeles)

À ne pas confondre avec [`bras_v2`](../bras_v2/README.md), le bras articulé.
