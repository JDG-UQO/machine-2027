# Test du magnétomètre

**Pas encore de code.** Ce dossier recevra le test du magnétomètre, qui doit détecter le métal caché dans les ballots de carton.

## Pourquoi

Sur les 30 ballots de carton, 6 contiennent du métal et rien ne les distingue à l'œil.

| Station | Ballot avec métal |
|---|---|
| Machine à papier | la bloque 30 s et annule le produit |
| Four | accepté |

Le robot doit donc reconnaître ces ballots avant de choisir la station.

## Capteur

HMC5883L (I2C), celui que le comité fournit.

## Essai prévu

1. Mesurer le champ sans ballot.
2. Approcher le ballot régulier, puis le ballot avec métal fournis par le comité, à plusieurs distances.
3. Vérifier que l'écart est assez net pour fixer un seuil.
4. Recommencer près des moteurs et des servos en marche : leurs aimants peuvent fausser la mesure.
