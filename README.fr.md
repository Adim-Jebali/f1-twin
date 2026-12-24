# Jumeau numérique F1 autonome : Monza

[English version](README.md) · [Vidéo de démo](https://github.com/Adim-Jebali/f1-twin/releases/tag/demo-v4)

![La voiture simulée sur le jumeau de Monza](docs/media/hero.jpg)

Une Formule 1 autonome sous **ROS 2 Humble (C++)**, dans un jumeau numérique du circuit de Monza (Unity 6), qui vise le record de la piste : **Max Verstappen, Q3 2025, 1:18.792**.

| | Jumeau autonome | Verstappen |
|---|---|---|
| Tour lancé (direct, ROS 2 + Unity) | **1:18.304** (4 tours entre 1:18.30 et 1:18.41, 0 sortie de piste) | 1:18.792 |
| Tour en mode qualification sur les capteurs (EKF, direct) | **1:18.56** | 1:18.792 |
| Secteurs (simulation, même code) | 25.674 / 26.460 / 26.156 s | 26.262 / 26.483 / 26.047 s |
| Tour théorique (commande optimale) | 76.68 s | |

> Le modèle véhicule est recalé sur la télémétrie de VER elle-même (temps de secteur, puis trace de vitesse). Le résultat montre que le jumeau reproduit le niveau de performance de VER ; il ne prouve pas qu'une vraie voiture autonome le battrait.

![Comparaison VER](docs/comparaison_ver.png)

## Architecture

```
Unity 6 (rendu, capteurs extéroceptifs)  <── ROS-TCP ──>  ROS 2 Humble (C++)
  LiDAR 32x1024, caméra RGB,                              f1_track         piste, repère de Frenet
  segmentation sémantique (vérité terrain)                f1_dynamics      bicyclette dynamique, Pacejka, aéro, ERS
                                                          f1_sensors       IMU, GNSS RTK, vitesse roue (bruit d'Allan)
                                                          f1_localization  EKF + localisation LiDAR (ICP point-à-ligne)
                                                          f1_mapping       carte LiDAR 3D (voxels, PCD)
                                                          f1_perception    U-Net MobileNetV3 (ONNX Runtime)
                                                          f1_control       MPC LTV (ADMM), politique RL (ONNX), pure pursuit
                                                          f1_bringup       launch, RViz, PlotJuggler
Hors ligne (Python) : télémétrie OpenF1, calibrage, trajectoire en temps minimal (CasADi/IPOPT),
                      clonage DAgger, SAC, recherche de politique (Optuna), entraînement U-Net
```

## Résultats par étape

| Étape | Résultat |
|---|---|
| Modèle véhicule calibré sur la télémétrie de VER (OpenF1) | tour quasi-statique 78.82 s |
| Trajectoire en temps minimal (OCP transitoire, modèle identique au simulateur C++) | 78.18 s, secteurs −0.01 / +0.33 / −0.22 s |
| EKF IMU + GNSS RTK | 8.4 cm RMSE |
| Carte LiDAR 3D de Monza | 1.5 M points, voxels 0.4 m |
| Localisation LiDAR **sans GNSS** | 2 cm (< 120 km/h) … 29 cm (> 280 km/h), 6.6 ms/balayage |
| MPC LTV en C++ (dynamique, QP condensé, ADMM, cercle d'adhérence) | 100 % de la vitesse visée, écart moyen 0.25 m |
| Clonage du MPC (DART + DAgger) → réseau inféré en C++ | 82.22 s (= MPC) |
| SAC initialisé par le clone | stable, sans gain sur le MPC (documenté) |
| Hybride MPC + recherche de politique par zone (Optuna, 250 essais ; le gain vient de là, pas du SAC) | 1:20.6 en direct |
| Recalage aéro/adhérence sur la trace de vitesse de VER, puis nouvelle ligne et nouveau réglage hybride | **1:18.30 en direct** (profil qualif, fragile : 2/40 sous perturbations) |
| Réglage robuste (pire cas sur 11 perturbations) | 1:20.22 en direct ; 29/40 sous perturbations |
| Conduite sur l'état estimé par l'EKF, puis GNSS coupé en roulant (LiDAR + IMU) | 1:20.34, puis 1:20.33 sans GNSS, 0 sortie |
| Hybride MPC + adhérence estimée en ligne (moindres carrés récursifs) | **35/40** sous perturbations avec un état bruité comme l'EKF (MPC robuste 29/40) ; 1:20.36 en direct sur EKF |
| IA d'imitation entraînée sur des voitures variées (randomisation de domaine) | 80.31 s, 25/40 (contre 18/40 sans) |
| MPCC (CasADi/IPOPT, modèle non linéaire) | 81.0 s, plus lent que le MPC : non intégré |
| Optimisation du réglage (aileron, équilibre, freinage) | réglage calibré conservé (aileron −15 % : +2.4 s en OCP) |
| Segmentation U-Net MobileNetV3 | mIoU 82 % (piste 99 %), 14 ms/image en C++ CPU |

Le détail de chaque étape, avec les échecs et leurs causes, est dans [docs/JOURNAL.md](docs/JOURNAL.md). [docs/STATE_OF_THE_ART.md](docs/STATE_OF_THE_ART.md) situe le projet par rapport aux dépôts de référence (TUMFTM, MPCC, f1tenth_gym, learn-to-race, AWSIM).

## Installation

Ubuntu 22.04, ROS 2 Humble, Unity 6000.3 LTS, GPU NVIDIA (4 Go suffisent).

```bash
cd f1-twin        # racine du dépôt cloné
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # casadi, optuna, torch, onnxruntime…
./scripts/set_workspace.sh   # chemin du dépôt dans les configurations ROS 2
# ONNX Runtime C++ (inférence RL et vision)
mkdir -p third_party && curl -L https://github.com/microsoft/onnxruntime/releases/download/v1.20.1/onnxruntime-linux-x64-1.20.1.tgz | tar xz -C third_party
source /opt/ros/humble/setup.bash
colcon build --base-paths src && colcon test --base-paths src
```

### Avec Docker (partie ROS 2, sans Unity)

Le Dockerfile n'a pas encore été testé (Docker n'est pas installé sur la machine de développement).

```bash
docker build -t f1-twin .
docker run --rm f1-twin colcon test --base-paths src     # tests
docker run --rm -it --net=host f1-twin                    # jumeau headless ; Unity se connecte depuis l'hôte
```

## Modes de conduite et sécurité

| Mode (`driving_mode`) | Tour nominal | Tours finis sur 40 tirages (état exact) | Idem, état bruité comme l'EKF | Usage |
|---|---|---|---|---|
| `mpc_qualif` | 78.23 s | 2 | — | tour rapide, conditions idéales |
| `mpc_robust` (défaut) | 80.23 s | 29 | 29 (médiane 80.56 s) | course |
| `mpc_hybrid` | 80.77 s | 35 | 35 (médiane 81.73 s) | course, adhérence inconnue |
| `mpc_safe` | 81.82 s | 38 | 38 (médiane 82.13 s) | conditions dégradées |
| `imitation` | 80.31 s | 25 | — | réseau ONNX (clone du MPC) |

Tirages : simulation hors ligne (libf1_gym, même modèle et même contrôleur que le jumeau), graine 7. « État exact » : le contrôleur reçoit l'état du simulateur. « État bruité » : bruit et biais mesurés en direct sur la sortie de l'EKF (vx : biais 0,15 m/s, écart-type 0,02 ; vy : 0,10 m/s ; r : 0,002 rad/s). Les temps « en direct » viennent du jumeau ROS 2 (état exact, sauf mention EKF).

- Changement en roulant, appliqué au passage de la ligne : `ros2 param set /controller driving_mode mpc_hybrid` (ou depuis le dashboard). Mode actif : `controller/driving_mode_active` ; adhérence estimée : `controller/mu_ratio`.
- Conduite sur capteurs : `controller_mpc_robust_ekf.yaml` (`state_source: ekf`). GNSS et LiDAR se coupent en roulant : `ros2 param set /ekf_localization use_gnss false`.
- Sécurité (mode EKF) : `controller/safety_state` = OK / DEGRADE (plus de recalage depuis 1 s : plus d'accélération) / ARRET (depuis 3 s : freinage jusqu'à l'arrêt). Les recalages LiDAR à plus de 3 m de l'estimation sont rejetés.

## Lancer le jumeau

```bash
source install/setup.bash
ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=127.0.0.1
ros2 launch f1_bringup twin.launch.py            # piste, dynamique, MPC, capteurs, EKF
LC_ALL=C.UTF-8 ~/Unity/Hub/Editor/6000.3.31f1/Editor/Unity -projectPath unity/F1Twin   # entre en Play tout seul
ros2 run f1_localization lidar_localizer_node --ros-args --params-file install/f1_localization/share/f1_localization/config/lidar_localizer.yaml
ros2 run f1_perception segmentation_node --ros-args --params-file install/f1_perception/share/f1_perception/config/segmentation.yaml
rviz2 -d install/f1_bringup/share/f1_bringup/rviz/lidar_map.rviz
```

## Dashboard web

`./dashboard/lancer.sh` ouvre http://localhost:5180 : position, prévisions du contrôleur, nuage de points, GPS et mode de conduite. Détails dans [dashboard/README.md](dashboard/README.md).

![Dashboard](dashboard/apercu.jpg)

## Cartes LiDAR

- `data/monza_lidar_map.pcd` : carte utilisée par la localisation (1,5 M points).
- `data/monza_lidar_map_v1.pcd` : version précédente.

Leur chemin est écrit dans les configurations ROS 2 par `./scripts/set_workspace.sh`.

## Reproduire les résultats hors ligne

```bash
.venv/bin/python scripts/mintime_segment.py --full --ds 6 --params data/params_margin96.yaml   # trajectoire
LINE=src/f1_track/data/raceline_mintime_speedfit96.csv PARAMS=src/f1_dynamics/config/f1_monza_speedfit.yaml \
  MODE=mpc_robust RAND=1 OUT=policy_bc_dr .venv/bin/python scripts/train_bc.py   # imitation randomisée
.venv/bin/python scripts/compare_drivers.py    # MPC, imitation, hybride sur les mêmes 40 tirages
.venv/bin/python scripts/robustness.py         # Monte-Carlo d'un profil
.venv/bin/python scripts/mpcc_proto.py         # prototype MPCC
.venv/bin/python scripts/tune_hybrid.py        # hybride MPC + recherche de politique
.venv/bin/python scripts/final_comparison.py   # comparaison avec VER
.venv/bin/python scripts/train_unet.py         # vision
```

## Limites connues et suite

- Le recalage sur la trace de vitesse est empirique : il néglige le transitoire des chicanes, et notre ligne n'est pas celle de VER. La sensibilité de l'adhérence à la charge n'est pas encore modélisée.
- La simulation ne déforme pas les balayages LiDAR (rayons instantanés) ; la fusion EKF + LiDAR est encore moins précise que le LiDAR seul à haute vitesse.
- Le modèle a environ 10 % d'adhérence de moins que les vraies F1 à basse vitesse (Rettifilo, Lesmo 2) ; la correction testée a été rejetée.
- Aucun pilote ne tient à −10 % d'adhérence sauf `mpc_safe` (et sa version adaptative).
- Le MPCC demande environ 270 ms par résolution en Python : il faudrait acados (SQP-RTI) en C++ pour le temps réel.
- YOLO11n reste à faire.

## Données et licences

- Code du projet : [licence MIT](LICENSE). Les contenus de tiers gardent leurs conditions : voir [THIRD_PARTY.md](THIRD_PARTY.md).
- `src/ros_tcp_endpoint` : Unity Technologies, Apache-2.0.
- Ligne médiane : [TUMFTM racetrack-database](https://github.com/TUMFTM/racetrack-database), LGPL-3.0.
- Télémétrie : [OpenF1](https://openf1.org).
- Carte : © contributeurs [OpenStreetMap](https://www.openstreetmap.org/copyright), ODbL.
- Textures : ambientCG (CC0).
- La monoplace est un modèle générique ; elle ne reproduit aucune voiture d'écurie.
- Projet étudiant indépendant, sans lien avec la Formule 1 ni avec une écurie.
