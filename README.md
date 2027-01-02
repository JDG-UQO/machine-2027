<div align="center">

# ⚙️ DÉFI MACHINE 2027

### Équipe UQO | Jeux de génie 2027

**Université du Québec en Outaouais**

Conception • Électronique • Programmation • Automatisation

---

**Construire. Tester. Optimiser. Compétitionner.**

</div>

## 📌 À propos

Bienvenue dans le dépôt de l'équipe de l'**Université du Québec en Outaouais (UQO)** participant au **Défi Machine des Jeux de génie 2027**.

Ce dépôt centralise le développement de notre machine, de la conception initiale jusqu'à sa préparation pour la compétition.

Il constitue l'espace de travail commun pour la **conception mécanique**, l'**électronique**, la **programmation**, la **documentation** et les **tests**.

---

## 🎯 Objectif

Notre mission est de concevoir et réaliser une machine capable de répondre aux exigences du **Défi Machine 2027**, tout en représentant l'UQO aux Jeux de génie.

| Domaine | Développement |
| :--- | :--- |
| ⚙️ **Mécanique** | Conception, CAO, fabrication et assemblage |
| ⚡ **Électronique** | Circuits, alimentation, capteurs et actionneurs |
| 💻 **Logiciel** | Programmation et architecture du système |
| 🔌 **Systèmes embarqués** | Microcontrôleurs et interfaces matérielles |
| 🤖 **Contrôle** | Automatisation et logique de fonctionnement |
| 🧪 **Validation** | Prototypage, essais et optimisation |

> **Objectif : développer une solution performante, fiable, robuste et conforme aux règlements du défi.**

---

## 🗂️ Structure du dépôt

```text
Defi-Machine-2027/
│
├── 📁 docs/             → Documentation du projet
├── 📁 hardware/         → Électronique, schémas et PCB
├── 📁 mechanical/       → CAO et conception mécanique
├── 📁 software/         → Code source de la machine
│   ├── 📁 main/         → Programme final du robot (encore vide)
│   ├── 📁 test/         → Programmes d'essai, un dossier par sous-système
│   └── 📁 simulation/   → Simulateur du robot
├── 📁 tests/            → Procédures et résultats de validation
├── 📁 resources/        → Ressources utiles
│
└── 📄 README.md
```

> La structure du dépôt peut évoluer au cours du développement.

---

## 💻 Développement logiciel

Le code nécessaire au fonctionnement de la machine est regroupé dans :

```text
/software
```

Les modules doivent, autant que possible, être développés et testés indépendamment avant leur intégration au système complet.

### ✅ Bonnes pratiques

- Utiliser des noms de variables et de fonctions explicites
- Commenter les sections importantes du code
- Tester les nouvelles fonctionnalités avant leur intégration
- Garder la branche `main` stable et fonctionnelle
- Utiliser des commits courts et descriptifs
- Documenter les modifications importantes

---

## 🔧 Conception matérielle

### ⚡ Électronique

Le dossier [`/hardware`](./hardware) regroupe les éléments associés aux systèmes électroniques de la machine.

- Schémas électriques
- PCB
- Diagrammes de câblage
- Documentation des composants
- Configurations électroniques

### ⚙️ Mécanique

Le dossier [`/mechanical`](./mechanical) regroupe les fichiers associés à la conception et à la fabrication.

- Fichiers CAO
- Assemblages
- Pièces individuelles
- Plans
- Documentation de fabrication

---

## 🧪 Tests et validation

Chaque sous-système doit être testé avant son intégration à la machine complète.

Les tests permettent notamment d'évaluer :

- ✅ Le fonctionnement des systèmes
- ✅ La répétabilité
- ✅ La fiabilité
- ✅ La compatibilité entre les sous-systèmes
- ✅ La conformité aux exigences du défi

Les programmes d'essai sont dans [`/software/test`](./software/test). Les procédures et résultats peuvent être regroupés dans :

```text
/tests
```

---

## 🌿 Organisation Git

### Branche principale

#### `main`

La branche `main` représente la version **stable et fonctionnelle** du projet.

### Branches de développement

Chaque fonctionnalité ou modification importante doit être développée dans une branche dédiée.

```text
feature/motor-control
feature/sensors

hardware/power-system

mechanical/chassis

fix/motor-calibration
```

### 📝 Convention des commits

Utiliser des messages courts permettant d'identifier rapidement la nature du changement.

```text
feat: add motor control module

fix: correct encoder reading

test: add sensor calibration

docs: update wiring documentation

hardware: update power distribution schematic
```

---

## 🤝 Contribution

Pour contribuer au projet :

1. **Créer une branche** à partir de la version actuelle du projet
2. **Effectuer les modifications** nécessaires
3. **Tester** les nouvelles fonctionnalités
4. **Documenter** les changements importants
5. **Créer un commit** clair et descriptif
6. **Ouvrir une Pull Request**
7. **Faire réviser** les modifications avant l'intégration à `main`

> **Ne pas intégrer directement une fonctionnalité non testée sur `main`.**

---

## 📚 Documentation

Le dépôt doit permettre aux membres de l'équipe de retrouver rapidement les informations nécessaires pour **comprendre, construire, programmer, tester et maintenir la machine**.

La documentation peut notamment contenir :

| Catégorie | Contenu |
| :--- | :--- |
| 🏗️ Architecture | Organisation générale de la machine |
| 💡 Conception | Choix techniques et justification |
| ⚡ Électronique | Schémas et câblage |
| ⚙️ Mécanique | Assemblages et fabrication |
| 💻 Logiciel | Architecture et fonctionnement du code |
| 🔧 Configuration | Paramètres et configurations du système |
| 🧪 Tests | Procédures et résultats |
| ⚠️ Problèmes | Problèmes connus et solutions |

---

## 👥 Équipe

<div align="center">

### Université du Québec en Outaouais

**Équipe Défi Machine**

### ⚙️ Jeux de génie 2027 ⚙️

Ce dépôt est utilisé pour le développement collaboratif de la machine représentant **l'UQO** aux Jeux de génie 2027.

</div>

---

## ⚠️ Règlements

Toutes les décisions de conception et de développement doivent respecter les **règlements officiels du Défi Machine des Jeux de génie 2027**.

En cas de divergence entre la documentation interne du dépôt et les règlements officiels, **les règlements de la compétition ont priorité**.

---

<div align="center">

## 🏆 Notre objectif

> ### Concevoir. Construire. Programmer. Performer.

Développer une machine dont l'équipe peut être fière et représenter l'**UQO** avec excellence aux **Jeux de génie 2027**.

### UQO × JDG 2027 ⚙️

</div>