# Robot Delta 4 axes - Commande, cinématique, trajectoires et repères

Ce projet regroupe le travail de l'équipe sur un robot **Delta à 4 axes** : 3 bras qui positionnent le plateau en XYZ, plus un servo qui le fait tourner autour de Z (axe 4), et une pince.

- Le **Raspberry Pi** (Python) calcule les trajectoires et les envoie au Teensy.
- Le **Teensy 4.1** (C++) les vérifie et les fait exécuter par les moteurs.
- Repères **utilisateur** (2 points) et **outil** (3 points), gardés par le Teensy d'un programme à l'autre.
- Tests d'usine (FAT), tests unitaires et visualisation 3D.

## Architecture

```
Raspberry Pi (Python)                     Teensy 4.1 (Communication/src/main.cpp)
  User.py, Test_Commandes.py, test.py       vérifie chaque matrice, puis la fait exécuter
  └─ Coords/fonctionrasp.py   ── UART ──>   ├─ Serial2 (RS485, Modbus RTU) -> 3 variateurs A6-RS (bras 1 à 3)
     calcule les angles moteurs  115200     ├─ Serial8 (TTL)               -> servo XC330 : rotation du plateau (axe 4)
     (cinématique, repères)      bauds      └─ Serial7 (TTL)               -> servo XC330 : pince
                                            USB : journal sur le PC, commandes de dépannage
```

| Liaison | Broches du Teensy | Réglages |
|---------|-------------------|----------|
| Raspberry Pi | Serial1 : RX1 0, TX1 1 | 115200 bauds, lignes de texte, `/dev/serial0` côté Raspberry |
| Variateurs A6-RS | Serial2 : RX2 7, TX2 8, DE/RE 2 | Modbus RTU 115200, adresses 1, 2, 3 |
| Pince (XC330) | Serial7 : RX 28, TX 29, OE 30 | Protocole DYNAMIXEL 2.0, 57600 bauds, ID 1 |
| Rotation (XC330) | Serial8 : RX 34, TX 35, OE 36 | Protocole DYNAMIXEL 2.0, 57600 bauds, ID 1 |

Chaque servo a son propre bus (SN74LVC2G241 en demi-duplex). Logique en 3,3 V, masses communes, TX et RX croisés.

## Structure du projet

```
.
├── User.py                          # Script de l'utilisateur : start(), mouvements, pince, stop()
├── Test_Commandes.py                # Menu : lancer une commande ou un test FAT, avec confirmation
├── test.py                          # Enchaîne des tests FAT (garder en commentaire ceux à ne pas lancer)
│
├── Coords/                          # Bibliothèque Python (côté Raspberry)
│   ├── fonctionrasp.py              # Toutes les commandes du robot (liaison avec le Teensy)
│   ├── Fonctions_Test.py            # Tests d'usine (FAT)
│   ├── trajectoires4Axes.py         # Trajectoires articulaires et linéaires, profils trapézoïdaux
│   ├── delta_transform.py           # Cinématique 4 axes, repères outil et utilisateur, calibrations
│   ├── rigid_transform.py           # Classe RigidTransform (fournie par le professeur)
│   ├── DeltaCoord_fixed (1).py      # Cinématique des 3 bras (dimensions mesurées)
│   ├── test_fonctionrasp.py         # Tests unitaires de fonctionrasp.py (sans robot)
│   └── test_fonctions_test.py       # Tests unitaires de Fonctions_Test.py (sans robot)
│
├── Communication/                   # Programme du Teensy 4.1 (projet PlatformIO)
│   ├── platformio.ini               # Environnement teensy41
│   ├── src/main.cpp                 # Programme du robot
│   ├── src/A6RS.cpp, include/A6RS.h # Bibliothèque des variateurs A6-RS (RS485, Modbus)
│   ├── src/Dynamixel.cpp, include/Dynamixel.h   # Servos DYNAMIXEL (pince et axe 4)
│   └── versions/main_state_machine.cpp          # Ancienne variante du programme (non utilisée)
│
├── Visualisation 3D/                # Simulation du robot dans le navigateur
├── requirements.txt                 # Paquets Python du PC
├── requirements_raspberry.txt       # Paquets Python du Raspberry Pi
└── README.md
```

## Contributions

| Membre | Travaux principaux |
|--------|--------------------|
| AlexisGillieaux | Cinématique delta, 4ème axe, trajectoires et diagrammes temps, repères outil / utilisateur (`delta_transform.py`) et leurs tests |
| Maxendre | Visualisation 3D (NiceGUI, VPython), programmes de pilotage Modbus et free drive, fonctions de points, repères et FAT |
| MpoyiHena | Communication Raspberry Pi ↔ Teensy (`Communication/`) |
| TIENSDONC | Première commande de la pince (moteur pas à pas), conversion angles → pas |

Les programmes de pilotage Modbus en C, la première commande de pince, le cahier des fonctions et des FAT (`M2/`) et les travaux du Q1 (robot Niryo) ont été retirés du dépôt lors du nettoyage de décembre 2026. Ils restent dans l'historique git (avant le commit `92a0109`).

---

## Installation

### Raspberry Pi

```bash
pip install -r requirements_raspberry.txt      # pyserial, numpy, matplotlib, scipy
```

Sur le Raspberry, la console série doit être désactivée et le port série activé (`raspi-config` > Interface Options > Serial Port : console « Non », port « Oui »), pour que `/dev/serial0` soit libre.

### PC

```bash
pip install -r requirements.txt                # + sympy, Pillow, nicegui, vpython, flask
```

### Teensy

Avec VS Code et l'extension PlatformIO, ouvrir le dossier `Communication/`, puis Upload (environnement `teensy41`, celui par défaut). En ligne de commande, depuis la racine :

```bash
pio run -d Communication -t upload
```

Le programme compile `main.cpp`, `A6RS.cpp` et `Dynamixel.cpp`. Le moniteur série (115200 bauds) affiche le journal du robot.

Réglages faits une fois au panneau de chaque variateur : voir l'en-tête de `include/A6RS.h` (C0A.00 à C0A.06, C00.07 = 3, zéro à 5000 avec le bras horizontal, la position augmente quand le bras descend).

---

## Utilisation

Sur le Raspberry, depuis la racine du dépôt :

```bash
python3 User.py                    # votre script
python3 Test_Commandes.py          # menu interactif (chaque action demande de taper OUI)
python3 Test_Commandes.py --tout   # toute la séquence start ... stop
python3 test.py                    # tests FAT décommentés dans test.py
```

Ces scripts ajoutent eux-mêmes `Coords/` au chemin de recherche de Python : ils marchent depuis n'importe quel dossier.

Exemple de `User.py` :

```python
start()                                                 # moteurs sous couple, puis homing
mouvement_point_joint([0, 0, -400, 0])                  # mouvement articulaire vers [x, y, z, rz]
mouvement_point_lineaire([50, 0, -400, 45], vitesse_mm_s=50)   # ligne droite, rotation de 45°
fermerpince()                                           # attend que le robot soit arrivé
mouvement_point_lineaire_z(50)                          # remonte de 50 mm
ouvrirpince()
print(getposition())                                    # (x, y, z, rz)
stop()                                                  # homing, descente, puis moteurs coupés
```

Les fonctions de mouvement rendent la main dès que le Teensy a accepté le mouvement. Les fonctions suivantes (`mouvement_point_*`, pince, `stop()`) attendent d'elles-mêmes que le robot soit arrivé ; sinon, appeler `attendre_fin_mouvement()`.

### Fonctions de `Coords/fonctionrasp.py`

| Fonction | Rôle |
|----------|------|
| `start()`, `homing()` | Remet sous couple les moteurs coupés (bras, pince, axe 4), puis homing : bras à la pose de homing, axe 4 à 0 (attend la fin) |
| `stop()` | Homing, descente en ligne droite de la bride à (0, 0, -460), puis coupure des bras, de la pince et de l'axe 4 |
| `desalimenter_servos(moteur="tous")`, `alimenter_servos(moteur="tous")` | Coupe / remet le couple de la pince et de l'axe 4 (`"tous"`, `"pince"` ou `"axe4"`) ; les bras restent tenus |
| `set_homing(x, y, z, rz)` | Nouvelle pose de homing (bride, repère robot), jusqu'au redémarrage du Teensy |
| `getposition(repere=None, outil=None)` | Position actuelle `(x, y, z, rz)` |
| `mouvement_point_joint(point)` / `mouvement_point_lineaire(point, vitesse_mm_s=100)` | Va à `[x, y, z, rz]` depuis la position actuelle |
| `mouvement_point_joint_x/y/z(n_mm)`, `mouvement_point_lineaire_x/y/z(n_mm, vitesse_mm_s=100)` | Déplacement relatif sur un axe |
| `mouvement_point_joint_axe4(n_deg)`, `mouvement_point_lineaire_axe4(n_deg)` | Rotation relative du plateau, entre -181° et +181° |
| `mouvementJoint(...)`, `mouvementLineaire(...)` | Mouvement complet avec départ, arrivée, vitesses et accélérations au choix |
| `fonctionrasp.deplacement_complet_joint(poses)`, `fonctionrasp.deplacement_complet_lineaire(poses)` | Enchaîne une liste de poses (pas exportées par `from fonctionrasp import *`) |
| `ouvrirpince(pourcentage=100)`, `fermerpince(pourcentage=100)` | Pince ; la fermeture serre la pièce avec une force limitée |
| `attendre_fin_mouvement()` | Attend la fin de tous les mouvements en cours et en file |
| `creer_repere_utilisateur(origine, point_x)`, `utiliser_repere(...)`, `repere_actif()` | Repère utilisateur |
| `creer_repere_outil(p1, p2, p3, longueur_outil_mm)`, `utiliser_outil(...)`, `outil_actif()` | Repère outil |
| `attendre_confirmation(message)` | Bloque jusqu'à ce que l'utilisateur tape `yes` |

### Repères utilisateur et outil

Les deux sont **gardés par le Teensy** (en mémoire vive) : un autre programme Python les retrouve, jusqu'au redémarrage du Teensy (retour au repère robot et à la bride). Le Python fait les conversions : le Teensy ne reçoit et ne renvoie que des angles moteurs et la position de la bride dans le repère robot.

- **Repère utilisateur, méthode 2 points** : `creer_repere_utilisateur(origine, point_x)`, avec des points `[x, y, z]` donnés dans le repère robot (aucun mouvement). Z est vertical vers le haut, X va de l'origine vers `point_x`, Y = Z ∧ X. Ensuite `utiliser_repere("utilisateur")` ou `"robot"`.
- **Repère outil, méthode 3 points** : la pointe de l'outil touche le même point fixe avec 3 rotations du plateau bien différentes (au moins 30° d'écart, par exemple -90, 0 et 90°). À chaque fois, relever la bride avec `getposition(repere="robot", outil="bride")`. Puis `creer_repere_outil(p1, p2, p3, longueur_outil_mm)`, avec la longueur mesurée à la règle (le plateau ne tourne qu'autour de Z : la longueur n'est pas mesurable par la méthode). La fonction affiche à combien de mm près les 3 poses visent le même point. Ensuite, positions et mouvements portent sur la pointe ; `utiliser_outil("bride")` ou `"outil"` change de l'un à l'autre.
- Restent toujours dans le repère robot et pour la bride : `set_homing`, le homing, `stop()` et la zone d'action.

### Limites et sécurités

| Limite | Valeur | Vérifiée par |
|--------|--------|--------------|
| Zone d'action de la bride | z de -460 à -250 mm, x² + y² ≤ 250² | Python, sur chaque point de chaque matrice |
| Cadre de la bride | x, y de -250 à 250 mm, z de -600 à -250 mm | Teensy |
| Angles des bras | -50° à 110° (0° : bras horizontal, 90° : bras pendant) ; 90°/s au plus | Teensy |
| Axe 4 | -181° à +181° autour de son zéro (câble de la pince) ; 180°/s au plus | Teensy (et Python pour les rotations relatives `*_axe4`) |
| Vitesse et accélération linéaires | 1 à 250 mm/s, 1 à 1000 mm/s² | Python |
| Matrices | 9999 points au plus, 8 mouvements en file d'attente | Python et Teensy |

- Le couple des bras n'est **jamais coupé** automatiquement, sauf par `stop()` (une fois le plateau descendu sous z = -390 mm) et par la commande `off` du PC, après confirmation. Un arrêt ou une erreur laisse les moteurs tenir leurs positions.
- La pince et l'axe 4 ne sont coupés que par `stop()` et `desalimenter_servos()` ; ils restent alors libres (la pince lâche sa pièce, le plateau se tourne à la main) jusqu'à `alimenter_servos()`, `start()` ou `homing()`. `ouvrirpince()` et `fermerpince()` remettent aussi la pince sous couple.
- Chaque matrice est vérifiée par le Teensy avant d'être acceptée : butées, vitesses, configuration possible pour le delta, cadre, et départ à la position actuelle du robot (ou à la fin du mouvement précédent).
- Variateur en défaut ou muet : le mouvement s'arrête, les autres moteurs tiennent, et le robot se remet sous couple dès que tout répond à nouveau.

---

## Teensy : `Communication/src/main.cpp`

### Protocole avec le Raspberry (une ligne de réponse par commande)

| Commande | Réponse |
|----------|---------|
| `PING` | `OK PRET POUR COMMUNICATION`, ou `ERROR ...` (robot pas prêt, ou mouvement précédent en échec) |
| `TYPE JOINT` ou `TYPE LINEAIRE`, `START_MATRIX`, lignes `a1 a2 a3 a4 duree_ms`, `END_MATRIX` | `MATRIX_DONE` (mouvement lancé ou mis en file) ou `ERROR_...` (raison) |
| `STOP` | `STOPPED` : fin de communication seulement, le robot continue son mouvement |
| `HOMING` / `SET_HOMING x y z t4` | `MATRIX_DONE` / `HOMING_SET` |
| `GETPOSITION` | `POSITION x y z t4` (bride, repère robot ; t4 = angle de l'axe 4) |
| `WAIT_MOTION` | `MOTION_DONE` quand tous les mouvements sont finis |
| `STOP_AFTER_MOVE` | `STOP_QUEUED`, puis coupure du couple (bras, pince, axe 4) à la fin du mouvement |
| `OPEN n` / `CLOSE n` | `OK OPEN n` / `OK CLOSE n` quand la pince a fini |
| `SERVO_OFF TOUS/PINCE/AXE4`, `SERVO_ON TOUS/PINCE/AXE4` | `SERVO_OFF_DONE`, `SERVO_ON_DONE` (coupure refusée pendant un mouvement) |
| `SET_FRAME x y z rz`, `USE_FRAME ROBOT/USER`, `GET_FRAME` | `FRAME_SET`, `FRAME_USED`, `FRAME ...` |
| `SET_TOOL x y z`, `USE_TOOL BRIDE/OUTIL`, `GET_TOOL` | `TOOL_SET`, `TOOL_USED`, `TOOL ...` |

Les angles des matrices sont en **centièmes de degré**, avec le même pas de temps `duree_ms` sur toutes les lignes. Une matrice JOINT contient un seul mouvement ; une matrice LINEAIRE est suivie en 16 segments.

### Commandes du moniteur série (PC)

`?` (état du robot), `pos` (angles et position), `live` / `live 100` (position en continu), `homing`, `arret` (arrête le mouvement, moteurs sous couple), `regl` (réglages d'asservissement des 3 variateurs), `off` (coupe le couple, confirmer par `oui` : les bras retombent), `on` (remet sous couple). Les commandes du Raspberry peuvent aussi y être tapées.

### Réglages principaux (en tête de `main.cpp`)

- Bras : zéro à 5000 pas (bras horizontal), homing par défaut à 0° (bride à z = -282,8 mm).
- Pince : fermée à 180°, ouverte à 230° (angles du servo), serrage à 70 % du courant maximum.
- Axe 4 : zéro à 1717 pas (150,9°), servo en mode « position étendue » (plusieurs tours) ; consignes toujours ramenées entre -181° et +181°. Le servo ne connaît sa position qu'à un tour près quand il démarre : avec des butées au-delà de ±180°, +179° et -181° donnent la même lecture. Au démarrage (ou à la remise sous couple), un plateau à 178° ou plus du zéro est donc laissé libre, à ramener à la main vers 0, câble détendu. `stop()` ramène l'axe 4 à 0 avant de couper : le cas ne se présente qu'après une rotation à la main ou une coupure de courant.
- `ARRET_Z_MAX_MM = -390` : `stop()` ne coupe le couple que si le plateau s'arrête plus bas.

---

## `Coords/` : cinématique et trajectoires

### Cinématique des 3 bras (`DeltaCoord_fixed (1).py`)

```python
angles = DeltaInverse([[0, 0, -300]])          # array (1, 3) : [θ1, θ2, θ3] en degrés
position = DeltaForward([[78.5, -61.8, 57.4]])  # array (1, 3) : [x, y, z] en mm
```

Le nom du fichier (espace et parenthèses) interdit `import` : `delta_transform.py` le charge par son chemin. Le fichier contient aussi `visualisation`, `resolution_xyz` et `visualisation_resolution`.

| Paramètre | Valeur | Signification |
|-----------|--------|---------------|
| `W_BASE` | 200 mm | Distance du centre du robot à l'axe d'un moteur (mesurée) |
| `R_BASE` | 400 mm | `2 × W_BASE` : coins du triangle de la base (dessin seulement) |
| `R_PLAT` | 50 mm | Distance du centre de la plateforme à un point d'attache (mesurée) |
| `L_BRAS` | 200 mm | Longueur des bras moteurs (mesurée) |
| `L_BARRE` | 450 mm | Longueur des bras parallèles, centre à centre des rotules (mesurée) |

Les mêmes valeurs sont dans `Communication/src/main.cpp` : les changer ensemble.

### Trajectoires (`trajectoires4Axes.py`)

| Fonction | Rôle |
|----------|------|
| `jointmotangles_trapezoidal(start, end, v_max_deg_s, a_max_deg_s2, dt, ...)` | Trajectoire articulaire synchronisée à profil trapézoïdal |
| `cartesian_trapezoidal_trajectory(start, end, v_max_mm_s, a_max_mm_s2, dt, ...)` | Droite du TCP en XYZ avec rotation `rz` synchronisée, profil trapézoïdal |
| `jointmotangles(...)`, `lineartrajectory(...)` | Versions à vitesse constante / discrétisation d'une droite |
| `verifier_cadre(angles)` | Vérifie que la bride reste dans le cadre en chaque point |
| `timediagram(...)`, `resume_trajectoire(...)` | Angles et vitesses en fonction du temps, résumé par moteur |

Les poses `[x, y, z, rz]` sont celles du TCP dans le repère utilisateur ; sans repère (`None`), c'est la bride dans le repère robot. Avec un outil excentré, le TCP suit la droite et la bride décrit une courbe.

```bash
python Coords/trajectoires4Axes.py     # démonstrations + graphiques dans Output/
```

### Repères (`delta_transform.py`, `rigid_transform.py`)

```
T_user_tcp    = T_base_user⁻¹ @ T_base_flange @ T_flange_tool         (angles -> pose du TCP)
T_base_flange = T_base_user   @ T_user_tcp    @ T_flange_tool⁻¹       (pose du TCP -> angles)
```

| Fonction | Rôle |
|----------|------|
| `DeltaInverse4`, `DeltaForward4` | Cinématique 4 axes sans repères (bride dans le repère robot) |
| `tool_frame_from_pose([x, y, z])`, `user_frame_from_pose([x, y, z, rz])` | Repères connus (dessin, mesure) |
| `calibrate_tool_frame(poses_bride, z_outil)` | Repère outil par la méthode des points (≥ 3 poses, rz différents) |
| `calibrate_user_frame_2points(origine, point_x)`, `calibrate_user_frame(points_3x3)` | Repère utilisateur (2 ou 3 points) |
| `delta_inverse_from_poses4`, `delta_forward_to_poses4` | Poses `[x, y, z, rz]` ↔ angles, avec repères |
| `poses4_user_to_base`, `poses4_base_to_user` | Repère utilisateur ↔ repère robot |
| `poses4_flange_to_tool`, `poses4_tool_to_flange` | Bride ↔ pointe de l'outil |

Un repère incliné est refusé : la plateforme d'un delta reste parallèle à la base, seule la rotation `rz` est possible.

---

## Tests

### Tests d'usine (`Coords/Fonctions_Test.py`, sur le robot)

| Test | Contenu |
|------|---------|
| `FAT_Répétabilité_Coins` | Huit déplacements vers quatre points, avec pause à chaque point |
| `FAT_Vitesse_Robot` | Vitesse linéaire et accélération maximales sur un trajet de 250 mm |
| `FAT_Aller_Retour` | Trajets A-B-A avec vitesse et accélération choisies à chaque segment |
| `fat_precision_robot` | Dix points aléatoires, en mouvement linéaire puis articulaire |
| `fat_linear`, `fat_joint` | Parcours A → B → C → A, linéaire ou articulaire |
| `FAT_Vitesse_Pince` | Ouverture puis fermeture de la pince, temps vérifiés sur une vidéo |
| `FAT_Angle_Pince` | Rotation de l'axe 4 sur toute sa course, angle mesuré |
| `FAT_Précision_Pince` | Rotations de -150° à +150°, angles mesurés (tolérance ±2°) |
| `FAT_Soulever_Charge` | Saisie d'un cube puis levée de 125 mm |

Les lancer avec `Test_Commandes.py` (menu) ou `test.py`. Les tests demandent de taper `yes` avant de bouger, sauf `fat_linear` et `fat_joint`.

### Tests unitaires (sans robot)

```bash
cd Coords
python -m unittest test_fonctionrasp test_fonctions_test
```

---

## Visualisation 3D

```bash
python "Visualisation 3D/Maxendre_NiceGui.py"     # http://localhost:8080
```

- `Maxendre_NiceGui.py` : interface web NiceGUI avec scène 3D du robot ; l'état `x, y, z, rz` est partagé entre tous les utilisateurs connectés, avec limites de déplacement et remise à zéro. Les points enregistrés vont dans `pointSaves.csv`.
- `Maxendre_Vpython.py` : modèle VPython « Robot Delta - Modèle réel » (axes, bras, plateau).
- `Maxendre_Flask.py`, `Main.emojic` : essais « Hello World » de technologies web.
- `Archives_*.txt` : anciennes versions.

---

## Conventions

- **Angles** en degrés, **positions** en millimètres.
- **Repère robot** : x, y horizontaux, z vertical, **négatif sous la base**. Angle d'un bras θ = 0 quand il est horizontal, positif vers le bas.
- **Pose** : `[x, y, z, rz]`, avec `rz` la rotation du plateau autour de Z. Le 4ème axe suit `θ4 = RAPPORT_AXE4 · rz + OFFSET_AXE4` (1 et 0 : entraînement direct).
- **Position inatteignable** : les fonctions de cinématique renvoient `NaN`, les fonctions de trajectoire lèvent une `ValueError`.

## Limites connues

- **Lignes droites approximatives** : les variateurs A6-RS n'acceptent que des vitesses entières en tr/min pour leurs 16 segments. Quand un bras doit tourner lentement, la bride s'écarte de la droite (jusqu'à environ 15 mm aux faibles vitesses). Le Teensy l'écrit dans son journal mais fait le mouvement. La vraie solution est de commander les variateurs en impulsions (step/dir) depuis le Teensy ; le PCB a déjà les liaisons Puls/Sign (broches 3, 4, 5, 6, 9 et 10).
- **Repères, outil et homing** sont oubliés au redémarrage du Teensy.
- Le sens de rotation de l'axe 4 (`AXE4_SENS`) est marqué « à vérifier » dans `main.cpp`.
- **VS Code** peut afficher « Import "fonctionrasp" could not be resolved » dans les scripts de la racine : ce n'est qu'un avertissement de l'éditeur. Pour le faire disparaître, ajouter `"python.analysis.extraPaths": ["./Coords"]` dans `.vscode/settings.json`.
- `.vscode/launch.json` contient encore une configuration « Essai moteur sur COM3 » pour un programme C retiré du dépôt : elle ne marche plus.
