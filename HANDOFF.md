# Passation : digital twin F1 autonome à Monza (ROS 2)

Commencé le 21/12/2026.

## 1. Machine

| Élément | Valeur |
|---|---|
| OS | Ubuntu 22.04.5 LTS, noyau 6.8 |
| ROS 2 | Humble (`/opt/ros/humble`) |
| GPU | RTX 2050, 4 Go VRAM, pilote NVIDIA 580.178 (CUDA 13.0), Vulkan présent (libvulkan1, mesa-vulkan-drivers) |
| CPU / RAM | 16 threads, 7,6 Go RAM + 3,8 Go swap |
| Disque | ~42 Go libres sur `/` avant CARLA (~20 Go après) |
| Python | 3.10.12 système |
| sudo | **mot de passe requis** : pas d'`apt` sans Adim. Installer en `pip3 install --user`. |

Règle impérative : **numpy doit rester en 1.24.4** (compatibilité ROS Humble). Toujours installer avec
`pip3 install --user -c ~/f1_twin_ws/constraints.txt <paquets>`.

Paquets Python déjà installés (--user) : `carla==0.9.16`, `fastf1 3.7.0`, `casadi 3.8.2`, `optuna 5.1.0`, `scipy 1.15.3`, `pandas 2.3.3`, `matplotlib`. Déjà présents avant : `torch 2.12.1+cpu` (pas de CUDA !), `ultralytics`, `opencv-python 4.8.1`.
À noter : torch est la version CPU. Pour entraîner les CNN sur la RTX 2050, il faudra une roue CUDA de torch (gros téléchargement, à valider avec Adim).

## 2. CARLA

- Version : **0.9.16** (Unreal 4). Choisie car c'est la dernière UE4, légère pour 4 Go de VRAM, avec ROS 2 natif (`--ros2`). CARLA 1.0 (nov. 2026, UE 5.8) et 0.10 sont trop lourdes pour cette carte.
- Chemin : `~/CARLA_0.9.16` (paquet précompilé, sans AdditionalMaps).
- Client Python : `pip3 install --user carla==0.9.16` (fait, roue cp310).

Commandes de lancement :

```bash
cd ~/CARLA_0.9.16
./CarlaUE4.sh -quality-level=Low -ResX=800 -ResY=600 -windowed      # visuel léger
./CarlaUE4.sh -quality-level=Low -RenderOffScreen                    # sans fenêtre
./CarlaUE4.sh -quality-level=Low -RenderOffScreen --ros2            # ROS 2 natif
```

Côté client, en développement : `settings.no_rendering_mode = True` et `synchronous_mode = True`, `fixed_delta_seconds = 0.02`.
Pour l'ODOMÉTRIE ROS 2 native, le véhicule doit avoir `role_name` = `hero` (ou `ego`) et l'attribut `ros_name`.
Résultat du test de lancement : voir section 6.

## 3. Choix techniques validés par Adim

- **Nœuds ROS 2 en C++** (rclcpp, ament_cmake). Python uniquement pour les scripts hors ligne (FastF1, raceline, calibration, entraînement).
- Code de niveau expert : paramètres en YAML, fichiers launch, tests (gtest / launch_testing), README, dépôt Git.
- Architecture (plan) : `f1_dynamics` (modèle usine, 1 kHz interne, 100 Hz publié), `carla_sync` (CARLA synchrone, pose imposée, 50 Hz), `track_server`, `controller` (pure pursuit / MPC / RL / hybride via paramètre), `lap_monitor` (rosbag2). La physique CARLA (PhysX) n'est pas utilisée : CARLA ne fait que l'affichage et les capteurs.
- Modèle véhicule : bicyclette dynamique 7 états, Pacejka, aéro, puissance limitée ; versions « usine » et « simplifiée ».
- Contrôle : MPCC non linéaire avec acados (SQP-RTI, < 10 ms), pure pursuit en référence.
- IA : calibration Optuna du twin ; MLP résiduel dans le MPC ; imitation + DAgger ; **SAC** (PPO en comparaison) en MLP 2×256 initialisé par imitation ; **hybride MPC + RL résiduel**.
- Perception : **U-Net encodeur MobileNetV3** (segmentation piste), **YOLO11n** (objets), **PointPillars** (LiDAR) ; Transformer (SegFormer) seulement en bonus comparatif.
- Inférence : export **ONNX**, exécution **TensorRT** dans les nœuds C++.
- Jamais CARLA et un entraînement en même temps (4 Go VRAM / 8 Go RAM).

## 4. Déjà commencé (jour 1, partiel)

- `~/f1_twin_ws/` créé avec `src/ scripts/ data/ cache/` et `constraints.txt`. Pas encore de dépôt Git ni de paquet ROS.
- `data/Monza.csv` : ligne centrale + largeurs du TUM racetrack-database (1 159 points, repère local).
- `scripts/build_monza_data.py` : télécharge le tour VER (FastF1), recale la piste TUM sur le GPS (ICP 2D), rééchantillonne tous les 2 m, calcule la courbure, écrit `data/monza.csv` (s, x, y, w_left, w_right, kappa) et `data/track_vs_gps.png`. **Non validé** : bloqué par le point ci-dessous.

**Blocage FastF1** : `fastf1.get_session(2025, 'Monza', 'Q').load()` échoue (`SessionNotAvailableError`). `livetiming.formula1.com/static/` répond 401 et le miroir `livetiming-mirror.fastf1.dev` n'a pas cette session. Le serveur Ergast (jolpi.ca) répond. Pistes :
1. Réessayer plus tard / mettre à jour fastf1 (`pip3 install --user -U -c constraints.txt fastf1`).
2. Vérifier l'année du record : 1:18.792 = Q3, GP d'Italie, 6 septembre 2025.
3. Repli : profil de vitesse issu d'une autre source publique, ou valider sur un tour Monza d'une année disponible (ex. 2024) en le signalant dans le rapport.

## 5. Prochaines étapes (dans l'ordre)

1. Vérifier le test CARLA (section 6), puis `ros2 topic list` avec `--ros2` : doit voir `/clock`.
2. Résoudre FastF1, lancer `python3 scripts/build_monza_data.py`, contrôler : longueur 5 793 m ± 0,5 %, écart GPS moyen < 5 m.
3. `git init` dans `~/f1_twin_ws`, `.gitignore` (build/ install/ log/ cache/).
4. Paquets ROS 2 C++ : `f1_msgs` (VehicleState, ControlCmd), `f1_dynamics` (modèle + intégrateur RK4, tests gtest de conservation / limites), `f1_track` (lecture monza.csv, projection Frenet), launch + YAML de paramètres.
5. Modèle CasADi Python (même équations que le C++, à garder synchronisés, idéalement génération de code CasADi → C), simulation quasi statique g-g-v, calibration Optuna (ClA, CdA, P, µ, répartition) avec bornes physiques. Livrable : courbe vitesse simulée vs réelle + RMSE (< 10 km/h visé).
6. Puis jours 3 à 7 du plan.

## 6. Test de CARLA

(à compléter à la fin de l'installation)
