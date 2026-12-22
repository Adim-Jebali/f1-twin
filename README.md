# Jumeau numérique F1 autonome — Monza

Une Formule 1 autonome sous **ROS 2 Humble (C++)**, dans un jumeau numérique du circuit de Monza (Unity 6), qui vise le record de la piste : **Max Verstappen, Q3 2025, 1:18.792**.

| | Jumeau autonome | Verstappen |
|---|---|---|
| Tour lancé (direct, ROS 2 + Unity) | **1:18.304** (4 tours entre 1:18.30 et 1:18.41, 0 sortie de piste) | 1:18.792 |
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
| Recalage aéro/adhérence sur la trace de vitesse de VER, puis nouvelle ligne et nouveau réglage hybride | **1:18.30 en direct** |
| Segmentation U-Net MobileNetV3 | mIoU 82 % (piste 99 %), 14 ms/image en C++ CPU |

Le détail de chaque étape, avec les échecs et leurs causes, est dans [HANDOFF.md](HANDOFF.md). [docs/STATE_OF_THE_ART.md](docs/STATE_OF_THE_ART.md) situe le projet par rapport aux dépôts de référence (TUMFTM, MPCC, f1tenth_gym, learn-to-race, AWSIM).

## Installation

Ubuntu 22.04, ROS 2 Humble, Unity 6000.3 LTS, GPU NVIDIA (4 Go suffisent).

```bash
cd ~/f1_twin_ws
python3 -m venv .venv && .venv/bin/pip install -r constraints.txt   # casadi, optuna, torch, onnxruntime…
# ONNX Runtime C++ (inférence RL et vision)
mkdir -p third_party && curl -L https://github.com/microsoft/onnxruntime/releases/download/v1.20.1/onnxruntime-linux-x64-1.20.1.tgz | tar xz -C third_party
source /opt/ros/humble/setup.bash
colcon build --base-paths src && colcon test --base-paths src
```

### Avec Docker (partie ROS 2, sans Unity)

```bash
docker build -t f1-twin .
docker run --rm f1-twin colcon test --base-paths src     # tests
docker run --rm -it --net=host f1-twin                    # jumeau headless ; Unity se connecte depuis l'hôte
```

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

## Reproduire les résultats hors ligne

```bash
.venv/bin/python scripts/mintime_segment.py --full --ds 6 --params data/params_margin96.yaml   # trajectoire
.venv/bin/python scripts/train_bc.py           # clonage DAgger du MPC -> models/policy_bc.onnx
.venv/bin/python scripts/tune_hybrid.py        # hybride MPC + recherche de politique
.venv/bin/python scripts/final_comparison.py   # comparaison avec VER
.venv/bin/python scripts/train_unet.py         # vision
```

## Limites connues et suite

- Le recalage sur la trace de vitesse est empirique : il néglige le transitoire des chicanes, et notre ligne n'est pas celle de VER. La sensibilité de l'adhérence à la charge n'est pas encore modélisée.
- La simulation ne déforme pas les balayages LiDAR (rayons instantanés) ; la fusion EKF + LiDAR est encore moins précise que le LiDAR seul à haute vitesse.
- YOLO11n, la vidéo de démo et la course à plusieurs voitures restent à faire.

## Données et licences

- Code : Apache-2.0.
- Télémétrie : [OpenF1](https://openf1.org).
- Carte : © contributeurs [OpenStreetMap](https://www.openstreetmap.org/copyright), ODbL.
- Textures : ambientCG (CC0).
- La monoplace est un modèle générique ; elle ne reproduit aucune voiture d'écurie.
