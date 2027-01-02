# Simulateur du robot, Défi Machine 2027

Conduire le robot sur le terrain du défi, sans le robot : à la radio (RadioMaster T8L) ou au clavier. La physique est calculée par [Genesis](https://github.com/Genesis-Embodied-AI/Genesis).

![Le chariot élévateur dans le simulateur, en mode Bras](docs/simulateur.jpg)

## Installer

Il faut [Python](https://www.python.org/downloads/) 3.12, 3.13 ou 3.14 en 64 bits (pas 3.15 : PyTorch 2.12.0 n'existe pas pour cette version), environ 4 Go sur le disque (9 Go avec la version NVIDIA de PyTorch) et une carte graphique qui gère OpenGL, même intégrée. Ouvrir un terminal dans ce dossier.

**Windows (PowerShell)**, en remplaçant 3.12 par la version installée

```powershell
py -3.12 -m venv .venv
.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

Si PowerShell refuse d'activer l'environnement, lancer d'abord `Set-ExecutionPolicy -Scope Process Bypass`.

**Linux**

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install torch==2.12.0 --index-url https://download.pytorch.org/whl/cpu
pip install -r requirements.txt
```

La troisième ligne évite de télécharger 5 Go de bibliothèques NVIDIA. La sauter pour utiliser `--gpu` avec une carte NVIDIA.

**macOS 15 ou plus récent (puce Apple)**

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

À chaque nouveau terminal, réactiver l'environnement (deuxième ligne) avant de lancer le simulateur.

### Quelle carte graphique ?

N'importe laquelle. Le calcul se fait sur le processeur, ce qui est plus rapide pour un seul robot, et la carte graphique ne sert qu'à l'affichage. L'option `--gpu` déplace le calcul sur la carte :

| Carte | Affichage | Calcul avec `--gpu` |
|---|---|---|
| NVIDIA | oui | oui |
| AMD | oui | expérimental dans Genesis, demande la version ROCm de PyTorch |
| Apple | oui | oui |
| Intel | oui | non, laisser le calcul sur le processeur |

## Lancer

```bash
python simuler.py
```

Le premier lancement prépare les modèles 3D et prend une minute ou deux. Ensuite, le simulateur cherche une carte USB. S'il n'en trouve pas, il passe au clavier.

| Option | Effet |
|---|---|
| `--source clavier` | clavier, même si une carte est branchée |
| `--source demo` | séquence automatique, sans rien toucher |
| `--source usb --port COM5` | carte USB sur un port précis (`/dev/ttyACM0` sous Linux) |
| `--source wifi` | ESP32-S3 sans fil |
| `--section 2` | départ dans la section 2, du côté des poches |

La souris fait tourner, déplacer et zoomer la caméra. `Z` rétablit la vue, `Retour arrière` remet le robot au départ, `F11` met en plein écran.

## Commandes

La radio et le clavier donnent exactement les mêmes ordres au robot. Le **Mode Christ** est le mappage retenu, et le simulateur démarre avec.

| Clavier | Radio | Action |
|---|---|---|
| `1` `2`, ou `Tab` | SE | mode Roues (SE = 0) ou Bras (SE = 1) |
| `↑` `↓` | manche droit vertical | Roues : avancer, reculer. Bras : sortir, rentrer la pince |
| `←` `→` | manche droit horizontal | Roues : glisser de côté |
| `A` `D` | manche gauche horizontal | Roues : tourner |
| `W` `S` | manche gauche vertical | Bras : monter, descendre |
| `O` `F` (maintenir) | S1 | Bras : ouvrir, fermer la pince |
| `Q` `E` | SC | poignet à −90°, 0° ou +90° |

**Mode Roues :** mêmes commandes et même sens de chaque roue que le programme du robot, [`roue.ino`](../test/roue/README.md). Le robot fait un seul mouvement à la fois, celui du manche le plus poussé, car ses quatre moteurs partagent le même signal STEP. Les vitesses et les accélérations du simulateur restent provisoires (`config.toml`).

- Après un changement de mode ou une perte de signal, le robot attend que les manches reviennent au centre. En mode Roues, le manche gauche vertical ne compte pas.
- Si la radio ou la carte se tait, le robot s'arrête.
- Une roue dans la rivière immobilise le robot jusqu'à `Retour arrière`, comme le veut le règlement.

### Mode Toni

L'ancien mappage reste disponible avec `F1`. Il peut combiner les mouvements des roues, ce que le robot ne fait pas.

![Commandes de la T8L en Mode Toni, conduite](docs/commande_conduite.jpg)

![Commandes de la T8L en Mode Toni, bras](docs/commande_bras.jpg)

## Brancher la radio

Il faut une RadioMaster T8L, un récepteur ExpressLRS déjà appairé avec elle, et un ESP32-S3 ou une Arduino Mega 2560. La carte lit la radio et envoie les canaux à l'ordinateur. Elle ne commande aucun moteur.

| Récepteur | ESP32-S3 | Arduino Mega 2560 |
|---|---|---|
| T (TX) | GPIO18 | 19 (RX1) |
| R (RX) | GPIO17 | **ne pas brancher** : la Mega sort du 5 V, le récepteur veut 3,3 V |
| GND | GND | GND |
| 5V | 5V | 5V |

1. Sur la page web du récepteur, régler la sortie série sur **CRSF, 115200 bauds**. La valeur d'origine, 420000, ne fonctionne pas avec ce programme.
2. Installer [PlatformIO](https://platformio.org/install), puis envoyer le programme :

   ```bash
   cd firmware
   pio run -e esp32s3_usb -t upload    # ESP32-S3
   pio run -e mega_usb -t upload       # ou Arduino Mega 2560
   ```

3. Laisser le câble USB branché. Sur un ESP32-S3 qui a deux prises, utiliser celle marquée `UART` ou `COM`.
4. Vérifier avec `python liaison.py` : les valeurs doivent suivre les manches.
5. Lancer `python simuler.py`.

Les canaux de la T8L de l'équipe sont déjà dans `config.toml`. Pour une autre radio, lancer `python identifier_canaux.py` et suivre les consignes. Le résultat, `canaux.json`, reste sur votre ordinateur.

**Sans fil.** Copier `firmware/include/WifiSecrets.example.h` sous le nom `WifiSecrets.h`, y mettre le réseau et son mot de passe, puis envoyer `esp32s3_wifi`. L'ordinateur doit être sur le même réseau. Git ignore `WifiSecrets.h` : ne jamais le publier.

## En cas de problème

| Symptôme | Solution |
|---|---|
| `carte introuvable` | Essayer un autre câble (certains ne font que la charge), installer le pilote CH340 ou CP210x sous Windows, ou préciser `--port` |
| `accès refusé ou port déjà ouvert` | Fermer le moniteur série. Sous Linux : `sudo usermod -aG dialout $USER`, puis rouvrir la session |
| `radio perdue` | Allumer la radio, vérifier l'appairage, le fil T et les 115200 bauds |
| Une commande agit à la place d'une autre | Lancer `identifier_canaux.py` |
| Le clavier ne répond pas | Cliquer dans la fenêtre du simulateur |
| Affichage lent | Baisser `anticrenelage` à 2 dans `config.toml` |
| Aucune fenêtre, par exemple par SSH | Ajouter `--source demo --sans-fenetre` |

## Limites du modèle

- **Base provisoire.** L'équipe de la base roulante n'a pas encore fourni ses fichiers. Le châssis en U, ses masses et ses vitesses sont supposés.
- **Gabarit de départ sans marge.** Le robot atteint 304,8 mm de haut et 302 mm de rayon, pour une limite de 304,8 mm. Le mât n'est qu'à 0,8 mm du plancher, ce qui est trop peu pour le vrai robot. Le robot doit partir dos à une paroi, l'autre à sa droite : dans l'autre sens, le rail de sortie dépasse à 328 mm.
- **Tablette du haut.** La pince y arrive, mais le levage est en butée. Le ballot sort en glissant, sans être soulevé.
- **Sortie de la pince.** Les 80 mm de course demandent un demi-tour complet au servo DS3218, sans aucune marge.
- **Assemblage du bras.** Les pièces viennent des STL. La position de celles qui ne sont pas imprimées (profilé, rails, bras NFC, tringle) est relevée sur une image de la CAO, à 2 mm près environ.
- **Roues et engrenages.** Le châssis suit la vitesse demandée avec une force limitée à 20 N, sans simuler l'adhérence des roues. Les dents ne transmettent pas d'effort.
- **Stations.** Ce sont des obstacles aux bonnes cotes, mais elles ne transforment rien.

## Modifier

| Quoi | Où |
|---|---|
| Vitesses, courses, zone morte, canaux | `config.toml` |
| Disposition du terrain | `terrain.toml` |
| Mappage de la radio | `commande.py` |
| Touches du clavier | `clavier.py` |
| Bras | `chariot.py` et le ZIP des STL dans `modeles/` ([détails](urdf/LISEZMOI.md)) |
| Base provisoire | `urdf/generer_base.py` |

Les modèles 3D sont refaits au lancement suivant. Avant de proposer un changement, lancer les tests :

```bash
python -m unittest           # logique, quelques secondes
python essai_genesis.py 1    # butées et étagère, avec la physique
python essai_genesis.py 2    # prise du rouleau au sol
```

### Terrain

Les cotes viennent du cahier de construction. La disposition est celle de la figure 1 du cahier du défi, qui n'est pas la finale : le comité la donnera au début de la dernière période Machine. Il suffira de changer `terrain.toml`, et les tests signaleront une station qui déborde ou qu'un robot de 1 × 1 pi ne peut pas atteindre.

Deux points restent à confirmer auprès du comité : la hauteur des zones de ressources (5 ¼ po ici d'après le plan de construction, 3 ¾ po dans le cahier du défi) et la place du distributeur de 6 po de la section 2, absent de la figure 1.

### Remplacer la base

1. Mettre l'URDF de la vraie base dans `urdf/` : x vers l'avant, y vers la gauche, le châssis comme racine, son repère au niveau du plancher.
2. Y ajouter un lien vide `support_bras` au pied du mât.
3. Dans `config.toml`, section `[base]`, indiquer le fichier, le nom des axes des quatre roues, leur diamètre, les vitesses et le type (`mecanum` ou `differentiel`).
