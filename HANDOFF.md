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

## 4. Fait pendant la nuit du 21/12

- Dépôt Git `~/f1_twin_ws` (commit initial). Build : `source /opt/ros/humble/setup.bash && colcon build && colcon test && colcon test-result`.
- **Outils Python hors ligne dans `~/f1_twin_ws/.venv`** (virtualenv isolé : fastf1 3.10, casadi, optuna, scipy, pandas, matplotlib). Il est isolé parce que fastf1 3.10 exige un numpy plus récent que celui de ROS. Lancer les scripts avec `.venv/bin/python scripts/...`.
- `data/monza.csv` : piste TUM rééchantillonnée tous les 2 m (s, x, y, w_left, w_right, kappa). Longueur **5 789 m** (réf. 5 793 m, −0,07 %). Courbure max 0,122 (R = 8 m à la chicane, un peu serré : lissage à revoir pour la raceline).
- `scripts/build_monza_data.py` : FastF1 + recalage ICP de la piste sur le GPS ; sans FastF1, il produit la piste TUM seule.
- Paquets ROS 2 **C++** (rclcpp, composants, C++17, -Wall -Wextra) :
  - `f1_msgs` : `VehicleState`, `ControlCmd` (steer_rate, throttle_brake ∈ [−1, 1]).
  - `f1_dynamics` : bibliothèque `vehicle_model` sans dépendance ROS (bicyclette 7 états, Pacejka, appui/traînée/DRS, puissance limitée, transfert de charge, ellipse d'adhérence, RK4) + nœud `f1_dynamics_node` (1 kHz interne, 100 Hz publiés : `vehicle_state`, `odom`, TF map→base_link, service `reset`, freinage de sécurité si plus de commande depuis 0,2 s). Paramètres dans `config/f1_monza.yaml`.
  - `f1_track` : bibliothèque `track` (lecture CSV, projection de Frenet locale O(1), interpolation, bords) + `track_server_node` (chemins latched `track/centerline|left_border|right_border`, `frenet_pose`).
  - `f1_bringup` : `ros2 launch f1_bringup twin.launch.py` (pose initiale calculée sur la ligne de départ).
- **14 tests gtest OK** (vitesse de pointe 320–380 km/h, freinage > 4 g à 300 km/h, ay bornée par l'ellipse, saturation du braquage, arrêt stable, pas de recul au freinage, Frenet sur cercle, cohérence de monza.csv). Vérifié en exécution : `vehicle_state` à 99,9 Hz, `frenet_pose` à s = 0 au départ.
- Bug corrigé pendant les tests : le frein faisait reculer la voiture à l'arrêt.
- CdA passé de 0,90 à 1,20 : avec 750 kW, 0,90 donnait 395 km/h en pointe, ce qui n'est pas réaliste.

- `scripts/qss_laptime.py` : simulation quasi statique (adhérence + appui, puissance, traînée, passes avant/arrière), lit le YAML du nœud C++, 0,7 s par tour. Résultat avec les paramètres non calibrés **sur la ligne centrale : 1:33.3**, 357 km/h en pointe, 55 km/h au minimum. L'écart avec 1:18.8 est attendu : la ligne centrale coupe mal les chicanes (la raceline du jour 3 corrigera cela), et le modèle n'est pas encore calibré. Graphique : `data/qss_speed.png`.

**Blocage FastF1** : depuis fin 2026, le livetiming F1 exige un compte (`F1_USERNAME` / `F1_PASSWORD`, message explicite de fastf1 3.10). Sans compte, aucune session ne se charge (2025 comme 2024). **Adim doit créer un compte F1 gratuit et exporter ces deux variables dans son terminal**. Ensuite : `.venv/bin/python scripts/build_monza_data.py` (recalage GPS + télémétrie VER).


## 4 bis. Fait le 21/12 après-midi

- **Télémétrie réelle sans compte F1** : `scripts/fetch_openf1.py` (API publique OpenF1, session 9908, pilote 1). Tour 17, **78,792 s**, 304 échantillons car_data et 311 de position (~3,7 Hz), écrits dans `data/ver_monza_2025_q.csv`. FastF1 n'est plus nécessaire.
- **Fidélité de la piste validée** : recalage ICP de la piste TUM sur le GPS du tour réel, écart moyen **1,60 m** et max 4,13 m (objectif du plan : < 5 m). Longueur 5 789 m (−0,07 %).
- **Raceline à courbure minimale** : `scripts/raceline.py` (QP itératif type TUM, L-BFGS-B borné, marge 1,2 m) → `data/raceline.csv` (s, x, y, psi, kappa, v, ax), recopiée dans `src/f1_track/data/`. 5 765 m. QSS non calibré : 1:25.8 sur la raceline, 1:34.6 sur la ligne centrale.
- **Calibration du twin (IA n°1)** : `scripts/calibrate.py` (Optuna TPE multivarié, 500 essais en ~15 s). Coût = RMSE vitesse + 2 × |écart de temps|, sur la distance recalée par le GPS. Résultat : **RMSE 30,6 → 13,0 km/h, tour QSS 78,80 s** (réel 78,792). Paramètres : µ 2,29, ClA 3,36, CdA 1,32, P 710 kW, brake_scale 0,50, traction_scale 1,47. Ils sont écrits dans `config/f1_monza_calibrated.yaml`, que le launch utilise par défaut. Graphique : `data/calibration.png`. Vitesse de pointe −2 %, Lesmo/Ascari −3 %.
- **Limites, à dire honnêtement dans le rapport** :
  - µ est en butée haute et brake_scale en butée basse : la calibration compense en partie une erreur par une autre (risque cité dans le plan).
  - Causes probables : les chicanes de la raceline TUM sont plus « ouvertes » que la trajectoire réelle (twin +17 à +30 % au minimum de vitesse des chicanes), et OpenF1 à 3,7 Hz lisse les freinages.
  - Pistes d'amélioration : ajouter les vibreurs/largeurs réelles aux chicanes, séparer µ longitudinal et latéral par essieu, raceline à temps minimal (CasADi/IPOPT) au lieu de courbure minimale.
- **Modèle C++ aligné** sur les deux nouveaux paramètres (`powertrain.brake_scale`, `tyre.traction_scale`).
- **Nouveau paquet `f1_control` (C++)** :
  - bibliothèque `pure_pursuit` : latéral pure pursuit, longitudinal feedforward ax + PI avec anticipation de 0,6 s ;
  - nœud `controller_node` : 100 Hz, chronométrage des tours sur `lap_time`, comptage des sorties de piste via `frenet_pose`, YAML `config/pure_pursuit.yaml`.
- Le launch `ros2 launch f1_bringup twin.launch.py` démarre maintenant piste + dynamique calibrée + contrôleur (option `controller:=false`).
- **Test en boucle fermée** (`test_closed_loop`, sans ROS) : un tour complet à 90 % du profil en **91,8 s**, écart moyen 1,0 m et max 3,3 m à la raceline. Gains réglés par balayage (lookahead 5 m + 0,15 s × v, gain de braquage 25). **16 tests OK.**

### Prochaines étapes conseillées
1. Raceline à temps minimal (CasADi + IPOPT, modèle complet) pour remplacer la courbure minimale.
2. Nœud `carla_sync` (C++, client LibCarla ou pont via ROS 2 natif) : CARLA synchrone, pose imposée depuis `f1_dynamics`, carte générée depuis `monza.xodr`.
3. MPCC acados en C++ (jour 4), puis résidu MLP, imitation, SAC (jours 5–6).

## 4 ter. Intégration CARLA et apparence F1 (21/12, fin d'après-midi)

- `scripts/make_xodr.py` génère `data/monza.xodr` (OpenDRIVE 1.4) : 965 arcs passant exactement par la ligne centrale (continuité 0,0 cm), une voie de chaque côté aux largeurs TUM, géoréférencée sur Monza (45,6156 N, 9,2811 E) pour le GNSS.
- `scripts/carla_bridge.py` (rclpy + API Python CARLA) fait la co-simulation :
  - charge la carte avec `generate_opendrive_world` ;
  - passe CARLA en synchrone à 50 Hz et place la voiture `hero` (physique CARLA désactivée) à la pose de `/odom` publiée par `f1_dynamics` ;
  - attache 5 capteurs avec `enable_for_ros()` : LiDAR 32 canaux, caméra RGB 640×360, segmentation sémantique, GNSS, IMU ;
  - caméra de suivi pour le spectateur.
  - **Vérifié** : la carte se charge, la voiture suit la dynamique sur la route Monza (`get_waypoint` → sur la route).
  - En Python par nécessité : le CARLA précompilé n'a pas de client C++ (LibCarla). Le pont ne fait que placer la pose ; la boucle temps réel reste en C++.
- **Pour avoir les capteurs sur ROS 2, CARLA doit être lancé avec `--ros2`** (le lancement 3D actuel d'Adim ne l'a pas), et tout doit tourner en `ROS_DOMAIN_ID=0` :
  `__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __VK_LAYER_NV_optimus=NVIDIA_only ./CarlaUE4.sh -quality-level=Low -ResX=800 -ResY=600 --ros2`
  puis `export ROS_DOMAIN_ID=0 && python3 scripts/carla_bridge.py` et `ros2 launch f1_bringup twin.launch.py`.
- **Limite mesurée** : avec le rendu 3D et 5 capteurs, CARLA ne tient que ~19 ticks/s, soit 0,37 × le temps réel, alors que le twin tourne en temps réel. L'affichage reste correct, mais les horodatages des capteurs prennent du retard.
  - À faire : piloter `f1_dynamics` sur `/clock` (`use_sim_time:=true`, avec des timers ROS au lieu des wall timers), ou baisser les capteurs (LiDAR 16 canaux, caméra 320×180).
- **Apparence F1** :
  - CARLA précompilé ne peut pas importer de nouveau véhicule (il faudrait l'éditeur UE4 compilé depuis les sources : ~130 Go et 16 Go de RAM minimum). Dans CARLA, la voiture affichée reste donc une Mini (`vehicle.mini.cooper_s_2021`) ; seule sa pose compte.
  - Solution retenue : **monoplace F1 générique en URDF** (`src/f1_bringup/urdf/f1_car.urdf.xacro`). Elle est faite de primitives, donc sans maillage externe ni licence, aux dimensions 2025 : empattement 3,6 m, ailerons, halo, pneus 305/405 mm.
  - Visualisation : RViz avec caméra de poursuite et bords de piste, via `ros2 launch f1_bringup view.launch.py`, à lancer en plus de `twin.launch.py`.
  - Option future : un maillage .dae/.stl de monoplace libre de droits (CC0) dans l'URDF, à valider par Adim (téléchargement et licence).

## 5. Prochaines étapes (version de la nuit) (dans l'ordre)

1. Vérifier le test CARLA (section 6), puis `ros2 topic list` avec `--ros2` : doit voir `/clock`.
2. Résoudre FastF1, lancer `python3 scripts/build_monza_data.py`, contrôler : longueur 5 793 m ± 0,5 %, écart GPS moyen < 5 m.
3. Simulation quasi statique g-g-v (Python, mêmes équations que `vehicle_model.cpp`) : temps au tour théorique sur la ligne centrale.
4. Calibration Optuna dès que la télémétrie est disponible.
5. Pour la suite : Modèle CasADi Python (même équations que le C++, à garder synchronisés, idéalement génération de code CasADi → C), simulation quasi statique g-g-v, calibration Optuna (ClA, CdA, P, µ, répartition) avec bornes physiques. Livrable : courbe vitesse simulée vs réelle + RMSE (< 10 km/h visé).
6. Puis jours 3 à 7 du plan.

## 6. Test de CARLA (21/12, ~04 h heure locale)

- Installé : `~/CARLA_0.9.16` (19 Go ; il reste 21 Go libres sur `/`).
- **Avec rendu (`-quality-level=Low -RenderOffScreen`) : tué par le noyau (OOM)** au chargement, deux fois, même en demandant Town01. La RAM (7,6 Go) et le swap (3,8 Go) se remplissent entièrement. L'argument de carte au lancement est ignoré : la carte par défaut reste Town10HD_Opt, la plus lourde.
- **Sans rendu (`-nullrhi -nosound --ros2`) : OK.** Le serveur occupe 5,5 Go de RAM. Client Python 0.9.16 connecté, mode synchrone à dt = 0,02 s : ~2 100 ticks/s, véhicule `hero` créé.
- **ROS 2 natif : OK, mais sur le domaine 0.** On voit `/clock`, `/carla/hero/vehicle_control_cmd` et `/carla/hero/ackermann_control_cmd`. **Attention : le `.bashrc` d'Adim fixe `ROS_DOMAIN_ID=30`, alors que CARLA publie sur le domaine 0.** Il faut lancer les nœuds avec `ROS_DOMAIN_ID=0` quand ils parlent à CARLA, ou choisir un seul domaine pour tout le projet.
- Commande qui marche aujourd'hui : `cd ~/CARLA_0.9.16 && ./CarlaUE4.sh -nullrhi -nosound --ros2`

**Mise à jour 21/12 après-midi : CARLA tourne en 3D sur le PC d'Adim.** Ce qui a marché (fait par Adim) : swap de 8 Go ajouté (`/swapfile2`), `vm.overcommit_memory=1`, et lancement forcé sur la RTX (le portable démarrait sur la puce intégrée) :
`cd ~/CARLA_0.9.16 && __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __VK_LAYER_NV_optimus=NVIDIA_only ./CarlaUE4.sh -quality-level=Low -ResX=800 -ResY=600`

Recommandations initiales (historique) :
1. Ajouter 8 Go de swap, comme le prévoit le plan :
   `sudo fallocate -l 8G /swapfile2 && sudo chmod 600 /swapfile2 && sudo mkswap /swapfile2 && sudo swapon /swapfile2`
2. Fermer les applications gourmandes (navigateur) avant de lancer CARLA.
3. Charger ensuite une carte légère, puis notre `monza.xodr` (jour 3), avec `client.load_world('Town01')` ou `generate_opendrive_world()`, plutôt que Town10HD.
4. Si ça ne suffit pas, rester en `-nullrhi` pour le développement : la dynamique et le RL ne dépendent pas du rendu.

## 7. Plantage CARLA au chargement de Monza (21/12, 16 h 30) : diagnostic

Symptôme : quand CARLA n'est pas lancé depuis le terminal d'Adim, `generate_opendrive_world(monza.xodr)` le fait planter à l'étape « Saving 2048 tiles » (navmesh piétons), avec `LowLevelFatalError ... Out Of Memory, trying to allocate 540672 bytes`. Il plante parfois même dès le démarrage, sur Town10HD.

Hypothèses écartées par mesure :
- RAM ou swap : 6 Go libres et 10 Go de swap au moment du plantage.
- Limites mémoire : aucune limite cgroup (`memory.max=max`) ni ulimit.
- Paramètres noyau : `vm.max_map_count` relevé à 262 144 ; `vm.overcommit_memory=1`.
- Environnement de lancement : même plantage dans un environnement vierge (`env -i`) et hors de l'application (`systemd-run --user`).
- Option `--ros2` : plante aussi sans.
- Géoréférence OpenDRIVE retirée, maillage allégé (vertex 6 m, sans murs) : plante toujours.

Mesuré : la mémoire vidéo monte à **3,76 Go sur 4** pendant la génération, même en démarrant sur la carte vide `/Game/Carla/Maps/OpenDriveMap` en 640×360.

Fait établi : à 15 h 20, avec un CARLA lancé par Adim depuis son terminal, la même carte s'est chargée et la voiture a roulé dessus.

Cause non prouvée. La piste la plus probable est la saturation de la mémoire vidéo de la RTX 2050 (4 Go) pendant la génération du maillage, un cas limite qui passe ou casse selon l'état du GPU.

Solutions dans l'ordre :
1. Adim lance CARLA depuis son terminal (cela a marché), puis le pont est lancé.
2. Fermer RViz et le navigateur pendant le chargement de la carte, puis les relancer.
3. Mode sans rendu (`-RenderOffScreen` ou `-nullrhi`) pour les capteurs ; RViz montre la monoplace.

## 8. CARLA supprimé, passage à Unity (21/12, 17 h)

Sur demande d'Adim : `~/CARLA_0.9.16` (19 Go) et le client Python `carla` ont été supprimés ; il y a 32 Go libres sur `/`.
On garde dans le dépôt `scripts/make_xodr.py`, `data/monza.xodr` et `scripts/carla_bridge.py` (historique, réutilisables avec un PC plus puissant).
Le rendu 3D passe sur Unity : voir `unity/README.md` et le projet `unity/F1Twin`.
Reste à faire : cloner ROS-TCP-Endpoint (branche main-ros2) dans `src/` (bloqué en attente d'autorisation), installer Unity Hub et Unity 2022.3 LTS (Adim : sudo + compte).

## 9. Fidélité physique (21/12, après-midi)
- qss_laptime.py : ERS (MGU-K 120 kW, 4 MJ/tour) + sensibilité à la charge des pneus.
- calibrate.py : calibre p_ice et mu_load_sens ; validation des temps par secteur via OpenF1.
- Résultat : RMSE 15.1 km/h, tour 78.824 s ; secteurs S1 -0.84 s, S2 +0.66 s, S3 +0.21 s.
- Problème ouvert : chicanes encore 18 à 32 % trop rapides. Cause probable : la trajectoire min-courbure est plus « ouverte » que celle d'un pilote, et il n'y a pas de modèle de pneu en température.
- Semaine prochaine :
  - trajectoire en temps minimal (CasADi) ;
  - report de l'ERS et du load-sens dans le C++ vehicle_model ;
  - modèle thermique des pneus ;
  - Unity 6.3 (ouvrir F1Twin, tester l'endpoint) ;
  - maquette 3D CC0.

## 10. Unity 6.3 opérationnel (21/12, soir)
- Corrections apportées :
  - culture invariante, car la virgule décimale fr/ar cassait le JSON du ROS-TCP-Endpoint ;
  - define `ROS2` (Standalone) ;
  - paquets inutiles retirés (purchasing, analytics, collab, multiplayer, xr) ;
  - Assets/Editor/AutoPlay.cs lance Play à l'ouverture.
- Lancement : endpoint (`ROS_IP:=127.0.0.1`) + `twin.launch.py` (ROS_DOMAIN_ID=0), puis Unity avec `LC_ALL=C.UTF-8`.
- TrackDecor.cs, première passe procédurale du décor :
  - asphalte, herbe et dégagements texturés ;
  - lignes blanches, vibreurs rouge et blanc ;
  - rails Armco, grillage ;
  - ~1400 arbres combinés ;
  - tribunes de la ligne droite, portique de départ ;
  - ciel procédural, brume, éclairage trilight.

### Plan « Monza réaliste » (prochaine session)
1. **Relief** : altitude réelle (SRTM / Copernicus GLO-30, Monza ~180–190 m) projetée sur le tracé, avec une Terrain Unity.
2. **OpenStreetMap (ODbL)** :
   - bâtiments : stands, paddock, tour de chronométrage ;
   - zones boisées du parc ;
   - tracé de la pit-lane et anneau de vitesse (banking) ;
   - routes de service.
3. **Textures PBR CC0** (ambientCG / Poly Haven) : asphalte, herbe, gravier, béton ; avec normal et roughness maps.
4. **Éclairage** : HDRI CC0 (Poly Haven) ; passer en URP/HDRP pour le post-traitement (exposition, AO, bloom).
5. **Éléments de piste** :
   - vibreurs réels (saucisses dans les chicanes) ;
   - panneaux de freinage 150 / 100 / 50 ;
   - piles de pneus, barrières TecPro ;
   - bacs à gravier de Parabolica (Curva Alboreto) et Ascari ;
   - pont Pirelli.
6. **Tribunes** : positions réelles (centrale, Parabolica, variante del Rettifilo) ; panneaux publicitaires génériques sans marque.
7. **Monoplace** : maillage 3D CC0 ou modélisé (Blender) aux cotes 2025 ; roues qui tournent et braquent depuis /vehicle_state.

## 11. Écart dans les chicanes : diagnostic (21/12, soir)
- Nouveaux outils (désactivés par défaut) :
  - `raceline.py --chicane_margin` : marge supplémentaire dans les virages serrés ;
  - `raceline.py --smooth` : lissage de la ligne centrale ;
  - `qss_laptime.Car.j_lat` : limite de jerk latéral, calibrable.
- Résultats :
  - marge chicane +1,5 m : pire (RMSE 20,6 km/h) ;
  - jerk latéral : l'optimiseur le pousse à 300 m/s³, donc inactif ; chicanes toujours +20 à +35 %.
- La ligne centrale TUM est assez serrée (R min 8 m à la variante del Rettifilo). L'écart vient de deux limites :
  - le QSS ignore le transitoire de lacet et le glissement combiné dans un changement d'appui ;
  - la ligne de courbure minimale n'est pas une ligne en temps minimal.
- Calibrage retenu : celui de la section 9 (tests colcon 16/16 OK).
  - Le jeu « mu 2.40 » rend la boucle fermée instable (écart 11 m) ; il a été écarté.
- **Vraie solution (semaine prochaine)** : problème de temps minimal transitoire (CasADi/IPOPT) avec le modèle bicyclette dynamique. La direction, les forces et l'ERS deviennent des commandes, et la vitesse en chicane sort de la dynamique au lieu d'être un plafond QSS.

## 12. Temps minimal transitoire + tableau de bord (21/12, fin)
- `scripts/mintime_segment.py` (CasADi/IPOPT) :
  - modèle bicyclette dynamique en repère de Frenet, Pacejka, ellipses par essieu, puissance, freins répartis ;
  - commandes séparées traction / freinage (en kN), initialisation sur la vitesse réelle de VER.
- 1re chicane (s = 600–1250 m) :
  - v min 74 km/h (VER 73 ; QSS 101) ;
  - temps 12,165 s (VER 12,365 s).
  - **Hypothèse confirmée : l'écart en chicane venait du QSS.**
- Suite : tour complet périodique (n, xi, vx, vy, r continus à s = 0 / L), ERS (état d'énergie), friction map TUM. Ensuite :
  - exporter la trajectoire et la vitesse vers raceline.csv ;
  - recalibrer contre VER par secteur ;
  - servir de référence au MPCC.
- `src/f1_bringup/plotjuggler/f1_engineer.xml` :
  - onglet Pilotage : vitesse, gaz/frein, braquage, ey ;
  - onglet Dynamique : ax/ay en g, lacet, dérive beta, charges Fz.
- Installation (Adim, sudo) : `sudo apt install ros-humble-plotjuggler-ros`
- Lancement : `ros2 run plotjuggler plotjuggler -l install/f1_bringup/share/f1_bringup/plotjuggler/f1_engineer.xml`
- À ajouter : delta-temps vs VER, secteurs et ERS (publier un topic `telemetry` depuis controller_node) ; HUD télémétrie Unity.
- docs/STATE_OF_THE_ART.md : feuille de route d'après TUM, MPCC, F1TENTH, L2R et AWSIM.

## 13. Temps minimal sur le tour complet (21/12, fin de journée)
- Commande : `.venv/bin/python scripts/mintime_segment.py --full --ds 6`
  - ~5 min et 800 itérations IPOPT, initialisation sur la vitesse VER et un lacet v·κ.
  - Avec ds 3 : pas de convergence en 25 min.
- Sorties : `data/mintime_lap.csv` et `data/raceline_mintime.csv` (format raceline). **Pas encore branché sur le jumeau.**
- Résultat avec les paramètres calibrés par le QSS : tour **77,92 s** (VER 78,79), RMSE 17,9 km/h.

  | Secteur | VER | Jumeau | Écart |
  |---|---|---|---|
  | S1 | 26,26 s | 26,88 s | +0,61 s |
  | S2 | 26,48 s | 26,24 s | −0,24 s |
  | S3 | 26,05 s | 25,43 s | −0,62 s |

  Vitesses mini : chicane 1 à 64 km/h (VER 73), Roggia 122 (111), Ascari 215 (196).
- Interprétation : µ = 2,29 avait été calibré avec le QSS, qui surestime les chicanes. Avec le modèle transitoire, ce µ est trop élevé dans les virages rapides.
- **Prochaine étape :** recalibrer (µ, ClA, freins) avec l'OCP dans la boucle Optuna ; utiliser ds 6 puis affiner, avec initialisation par la solution précédente.
- Ensuite : brancher raceline_mintime.csv (contrôleur + Unity), ajouter l'ERS dans l'OCP, puis le MPCC.

## Réglages écran modifiés le 22/12 (réversible)
- idle-dim : true -> false ; screensaver idle-activation-enabled : true -> false
- idle-delay était déjà 0 (jamais), veille auto 'nothing'. Inhibiteur systemd 'F1 twin' 12 h.
- Restaurer : gsettings set org.gnome.settings-daemon.plugins.power idle-dim true ; gsettings set org.gnome.desktop.screensaver idle-activation-enabled true

## 14. Capteurs proprioceptifs + EKF (22/12, nuit)
- `f1_sensors/proprio_sensors_node` (C++) :
  - IMU 100 Hz : gyro/accéléro, bruit blanc + biais en marche aléatoire (Allan), cap AHRS ;
  - GNSS RTK 10 Hz : σ 2 cm, latence 50 ms ; publie NavSatFix (origine Monza) et odom en repère map ;
  - vitesse roue : erreur d'échelle 0,3 %.
  - Config : `f1_sensors/config/proprio_sensors.yaml`.
- `f1_localization/ekf_node` (C++, Eigen) :
  - état [x, y, psi, vx, vy, biais gyro], prédiction pilotée par l'IMU, forme de Joseph ;
  - GNSS avec compensation de latence, cap AHRS à 10 Hz, vitesse roue ;
  - publie /localization/odom et /localization/error_m (comparé à la vérité /odom).
- Lancés par défaut dans `twin.launch.py` (argument `sensors:=true`).
- Tests colcon : 23/23. En direct : **RMSE position 8,4 cm**, max 0,92 m (pendant la convergence initiale).
- Astuce : si `ros2 topic` plante (`!rclpy.ok()`), faire `ros2 daemon stop`.
- Restent : LiDAR 3D, caméra RGB et segmentation dans Unity (ROS-TCP), puis le recalage LiDAR dans l'EKF.

## 15. Capteurs extéroceptifs Unity (22/12, nuit)
- `Assets/Scripts/SensorSuite.cs`, ajouté à la voiture par TwinBootstrap :
  - LiDAR 32 × 1024 (RaycastCommand, MeshColliders ajoutés au décor) → /sensors/lidar/points (PointCloud2 xyz + intensité, lidar_link) ;
  - caméra RGB 640×360 → /sensors/camera/image_raw ;
  - segmentation → /sensors/segmentation/image_raw : shader de remplacement `Resources/F1Seg.shader`, couleur de classe par MaterialPropertyBlock, 12 classes (table `SensorSuite.Classes`).
- Débits mesurés : environ 10 Hz chacun (`scratchpad rate.py`). Aperçu : docs/capteurs_camera_seg.png.
- Relancer Unity : `pkill -f "Editor/Unity -projectPath"; rm -rf unity/F1Twin/Temp/__Backupscenes`, puis lancer avec `LC_ALL=C.UTF-8 DISPLAY=:1`.
  - Sans le rm, la boîte « Recovering Scene Backups » bloque le démarrage.
- OSM : routes et anneau coupés à moins de 8 m + demi-largeur de la ligne médiane (ils recouvraient la piste GP).
- Calibrage temps minimal : `log_run/calib_mintime.log`. Le meilleur jeu est écrit dans `src/f1_dynamics/config/f1_monza_mintime.yaml` à la fin du Nelder-Mead.

## 16. Calibrage temps minimal + suivi par pure pursuit (22/12, ~02h)
- Calibrage Nelder-Mead (30 évaluations, NLP paramétré, départs à chaud), journal `log_run/calib_mintime.log`.
  - Meilleur : mu 2,1823, ClA 3,221, brake_scale 0,55 → **tour 78,905 s** (VER 78,792), secteurs −0,05 / +0,34 / −0,18 s, RMSE 18,5 km/h.
  - Écrit dans `src/f1_dynamics/config/f1_monza_mintime.yaml` (corrigé à la main avec ces valeurs).
- **NLP non convexe** : à froid, les mêmes paramètres donnent 80,87 s (autre minimum local).
  - Ajout de `--params` et `--homotopy` (continuation 0,25 → 1, repli sur l'itéré courant) pour retrouver la bonne solution.
  - Relancé en tâche de fond : `log_run/homotopy.log`.
- test_closed_loop accepte maintenant les surcharges `RACELINE=<csv>` et `SPEED_SCALE=`.
  - Pure pursuit sur la ligne temps minimal : 93,35 s à 90 % ; à 95 %, sortie de 8 m à s = 2206.
  - Sur la ligne de courbure minimale : 91,8 s.
  - **Conclusion : le pure pursuit est le facteur limitant → MPC.**
- MPC prévu (choix d'expert, comme le découplage de TUM mod_vehicle_dynamics_control) :
  - latéral : LTV-MPC sur [ey, epsi, vy, r], horizon 1,5 s à 50 ms, braquage borné, QP résolu par ADMM maison (Eigen) ;
  - longitudinal : anticipation par ax_ref de la trajectoire, plus PI de vitesse.
  - acados/OSQP ne sont pas installés.

## 17. Feuille de route validée par Adim (22/12, 02h) : « point par point jusqu'à terminer le projet »
1. Adhérence (fait, 78,905 s)
2. Trajectoire temps minimal sur le contrôleur et dans Unity
3. MPC en C++ (en cours)
4. Carte LiDAR 3D de Monza : tour lent, fichier .pcd visible dans RViz, puis localisation LiDAR (NDT/ICP + déformation corrigée par l'IMU) dans l'EKF. Erreur mesurée à 100, 200 et 300 km/h.
5. RL : imitation du MPC, puis SAC, puis hybride MPC+RL
6. Vision : U-Net MobileNetV3 (segmentation), YOLO11n
7. Comparaison finale face à VER (tour, secteurs, delta-time)
8. Rapport, vidéo de démo, préparation du dépôt GitHub

Bonus plus tard : course à plusieurs voitures, MATLAB.

## 18. MPC branché dans le jumeau (22/12, ~03h30)
- `f1_control/mpc.{hpp,cpp}` : MPC LTV sur le modèle bicyclette dynamique en erreur [ey, epsi, vy, r, delta].
  - Rigidités Pacejka B·C·mu·Fz avec l'appui aéro, discrétisation par 10 sous-pas.
  - QP condensé, N 30 × 50 ms, contraintes de boîte sur le braquage et sa vitesse, ADMM maison (forme OSQP) à chaud.
  - Longitudinal : feedforward ax + PI, avec limiteur de traction par cercle d'adhérence (a_y = v·r).
- Le nœud controller choisit `type: mpc | pure_pursuit`. Config `controller_mpc.yaml`, ligne `raceline_mintime.csv`.
- twin.launch.py : arguments `dyn_params` (défaut f1_monza_mintime.yaml) et `ctrl_params` (défaut controller_mpc.yaml).
- Tests :
  - `test_closed_loop` contient un test MPC à 100 % sur la ligne temps minimal : tour 83,6 s, écart moyen 0,28 m, max 2,4 m ;
  - pure pursuit plafonné à 90 % ;
  - la ligne QSS fait partir la voiture en tête-à-queue à la Roggia à 100 %, car la vitesse QSS dans les chicanes est surestimée.
- **En direct (ROS 2), 4 tours : 1:23,483 / 1:23,539 / 1:23,447 / 1:23,418, 0 sortie de piste.**
- Écart restant avec la ligne OCP (80,87 s) : retard en vitesse sur les droites (environ 4 m/s). Piste : MPC longitudinal intégré, ou feedforward de force depuis l'OCP.
- `unity/COLCON_IGNORE` ajouté (colcon voyait un paquet Unity). Toujours construire avec `colcon build --base-paths src`.
- StreamingAssets/raceline.csv = ligne temps minimal (panneaux de freinage recalculés au lancement d'Unity).

## 19. Diagnostic de l'écart MPC (83,2 s) / ligne OCP (80,8 s)
- Longitudinal : remplacé par l'inversion du modèle (force requise = m·(a_ref + 4·e_v) + traînée + roulement → part de puissance ou de freinage).
  - En ligne droite, la vitesse suit désormais la ligne à 0,1 m/s près : **l'écart des droites venait de l'accélérateur (0,8 au lieu de 1)**.
  - Gain : 83,6 → 83,2 s.
- L'écart restant (2,4 s) se perd **dans les virages** : Lesmo +0,6 s, Ascari +0,35 s, Parabolica +0,6 s.
  - Au-delà de friction_margin 0,95, la voiture part en tête-à-queue.
  - Cause : **les modèles de l'OCP (Python, ellipses par essieu) et du simulateur C++ (vehicle_model) diffèrent** sur le glissement combiné et la limite de traction.
  - À faire (priorité avant le RL) : une seule source de vérité. Soit réécrire l'OCP avec exactement les équations de vehicle_model.cpp, soit l'inverse, puis recalibrer.

## 20. Carte LiDAR 3D (22/12, ~03h50)
- Paquet `f1_mapping` (C++) :
  - `VoxelMap` : grille de voxels, point moyen par voxel, export et lecture PCD binaire ;
  - `lidar_mapper_node` : pose interpolée à l'horodatage du balayage, carte publiée sur /map/cloud (latched), PCD écrit à l'arrêt (SIGINT).
- Tour lent de cartographie : MPC à speed.scale 0,35, tour en 3:51.
  - `data/monza_lidar_map.pcd` : 1,81 M points, voxels 0,4 m, portée 80 m, 29 Mo, ignoré par git.
  - Aperçu : docs/carte_lidar_monza.png.
- Commande de relance :
  `ros2 launch f1_bringup twin.launch.py controller:=false` + `ros2 run f1_control controller_node --ros-args --params-file .../controller_mpc.yaml -p speed.scale:=0.35` + `ros2 run f1_mapping lidar_mapper_node --ros-args --params-file .../lidar_mapper.yaml`
- RViz : `rviz2 -d install/f1_bringup/share/f1_bringup/rviz/lidar_map.rviz`
- Étape suivante : localisation LiDAR. Recalage scan → carte (NDT ou ICP point-plan, initialisé par l'EKF, déformation corrigée par l'IMU), injecté dans l'EKF comme mesure de position et de cap ; erreur mesurée à 100, 200 et 300 km/h.

## 21. Localisation LiDAR sur carte, sans GPS (22/12, ~04h40)
- `f1_localization/scan_matcher` : ICP 2D (x, y, cap) point-à-ligne.
  - Normales par ACP, uniquement sur les voisinages linéaires ; poteaux et arbres en point-à-point.
  - Huber, distance d'appariement décroissante, covariance (JᵀJ)⁻¹σ². Sol exclu (z > 0,5 m).
  - Test unitaire « couloir de piste ».
- `lidar_localizer_node` : a priori EKF interpolé à l'horodatage → /localization/lidar_pose (avec covariance) + /localization/lidar_diag [v, err, err_apriori, rmse, inliers, ms, ok, n].
- EKF : abonné à lidar_pose (position + cap, latence compensée). Paramètres `use_gnss` / `use_lidar` ; le GNSS sert toujours à l'initialisation.
- **Correctif clé côté Unity** : les capteurs (LiDAR, caméras) sont générés à la pose EXACTE de la dernière /odom et horodatés avec son stamp (`TwinBootstrap.ExactPos/ExactStamp`). Avant, le lissage d'affichage et la latence TCP décalaient les mesures de plusieurs mètres.
  - Carte refaite après ce correctif : 1,52 M points ; l'ancienne est dans data/monza_lidar_map_v1.pcd.
- Essai à pleine vitesse, **GNSS coupé**, MPC, 3 min (1737 balayages, 100 % recalés, ICP 6,6 ms en moyenne). Résultats (docs/lidar_loc_run.txt) :
  - 0-120 km/h : ICP 1,9 cm (p95 3,4) | EKF 9,6 cm
  - 120-220 : ICP 13,6 cm | EKF 21,7 cm
  - 220-280 : ICP 11,2 cm | EKF 24,4 cm
  - 280-400 : ICP 28,8 cm (p95 67) | EKF 40,4 cm
- À améliorer :
  - l'EKF est moins bon que l'ICP seul : régler sigma ICP et latence (le balayage arrive environ 50-100 ms après son stamp) ;
  - en ligne droite, l'erreur le long de la piste domine (dégénérescence) ;
  - pas de déformation de balayage dans la simu (rayons instantanés) : à ajouter pour le réalisme.
- Essai sigma_floor 0,15 (pendant un calcul OCP qui charge le CPU) : nettement moins bon (EKF 0,7-1,2 m) → on garde 0,03. À refaire sans charge CPU ; piste : la latence réelle du balayage.
- SAC v1 (Q×10, clonage décroissant à 0, alpha auto) : la politique s'effondre dès 25 k pas (sortie à 977 m). v2 : Q normalisé ×1, clonage avec plancher de 20 %, alpha fixé à 1e-3, lr acteur 1e-5.

## 22. Modèle unifié OCP = simulateur C++ et nouvelle ligne (22/12, ~04h30)
- `mintime_segment.py` utilise par défaut les équations exactes de vehicle_model.cpp :
  - aéro sur |v|², transfert de charge longitudinal (h_cg) ;
  - Pacejka avec E, capacité latérale réduite par Fx, roulement.
  - L'ancien modèle reste disponible avec `--legacy_model`.
- Résultats :
  - Unifié, mu nominal : la ligne est trop agressive, tête-à-queue dans la chicane 1 en boucle fermée.
  - **Unifié, mu −4 % (data/params_margin96.yaml)** : ligne 78,68 s → `src/f1_track/data/raceline_mintime_unified96.csv`. MPC en test : 81,41 s (fm 0,93).
  - Homotopie (ancien modèle) : 78,18 s, secteurs −0,01 / +0,33 / −0,22 s. Copie dans `raceline_mintime_legacy78.csv`, qui sert aussi pour `raceline_mintime.csv`, le clonage et le SAC.
- Jumeau en direct (controller_mpc.yaml : ligne unified96, q_ey 6, friction_margin 0,9), sous charge CPU (SAC en entraînement) :
  - 1er réglage (fm 0,93, q_ey 3) : tour 1 en 1:21,47 propre, tour 2 avec 4 sorties à la Parabolica (marge de stabilité trop faible face au jitter) ;
  - **réglage robuste : 4 tours en 1:21,80 / 1:21,82 / 1:21,83 / 1:21,85, 0 sortie.**
- RL :
  - libf1_gym (C, ctypes) ; clonage DART + 4 itérations DAgger → policy_bc.onnx : 82,22 s, identique en Python et en C++ ONNX Runtime (test_closed_loop) ;
  - SAC v2 en cours (log_run/train_sac.log).
  - À refaire sur la ligne unified96 une fois le SAC validé.

## 23. Vision : U-Net MobileNetV3 (22/12, ~05h40)
- `scripts/record_vision.py` : paires RGB/segmentation publiées par Unity, appariées par stamp, réduites à 320×180.
  - Couleurs converties en 13 classes. 1500 paires dans data/vision/monza_seg_a.npz (ignoré par git).
- `scripts/train_unet.py` : U-Net sur encodeur MobileNetV3-Large (ImageNet), prises à 1/2 … 1/32.
  - Perte CE pondérée ENet + Dice, précision mixte, OneCycle, augmentations lumière/teinte/miroir ; 25 époques, 8 min.
- **mIoU de validation 82,3 %** (validation = 15 % final du parcours, portion de piste non vue).
  - Piste 99, vibreur 95, dégagement 98, herbe 96, barrière 97, bâtiment 90, végétation 96, voiture 99, ligne 85.
  - Route OSM 51 et panneau 0 : classes trop rares.
- Latence GPU fp16 : 7,1 ms/image. Exports : models/unet_mnv3.onnx (+ .pt). Figure : docs/vision_unet.png.
- À faire : nœud C++ d'inférence (ONNX Runtime ; TensorRT si GPU), plus de diversité (positions latérales, météo/heure), YOLO11n.
- Nœud C++ `f1_perception/segmentation_node` (ONNX Runtime CPU, 4 threads) : **14,4 ms par image en moyenne (max 20 ms), à 9,4 Hz en direct** dans le jumeau → /perception/segmentation (mono8) et /perception/segmentation_color (RViz).
- SAC v2 arrêté à 100 k pas (64 pas/s, entraînement CPU/GPU partagé) : stable autour de 82,2-82,7 s, sans dépasser le clone (82,22 s) ; un effondrement passager à 75 k. Conclusion : sur un expert MPC déjà proche de l'optimum, le SAC brut progresse trop lentement → hybride MPC + recherche de politique (optimisation bayésienne des réglages MPC par zone, sur libf1_gym).

## 24. Hybride MPC + apprentissage (22/12, ~06h30)
- `scripts/tune_hybrid.py` : recherche de politique (Optuna TPE, 250 essais) sur libf1_gym.
  - Réglages : friction_margin, q_ey, accel_gain, brake_preview, stiffness_scale, plus une **échelle de vitesse par zone** (6 zones, `MpcParams::zone_scale`).
  - Objectif robuste : tour lancé, plus 2 départs perturbés.
- Simulation : 81,76 → **80,55 s**. Meilleur jeu écrit dans controller_mpc.yaml.
  - Les zones 3 à 5 butent à 1,04 : le plafond peut être relevé, à valider en direct.
- **En direct : 1:20,616 / 1:20,707 / 1:20,727 / 1:21,138, 0 sortie de piste.**

## 25. Comparaison finale face à VER (scripts/final_comparison.py, docs/comparaison_ver.png et .txt)
- Tour lancé du jumeau (MPC hybride) : **80,600 s contre 78,792 s, soit +1,81 s**.
  - S1 −0,72 s | S2 +1,53 s | S3 +1,00 s.
  - V max 359 km/h (VER 348).
  - V min : Rettifilo 64 (73), Lesmo 2 178 (208), Ascari 157 (195), Parabolica 186 (217).
- **Diagnostic** : trop rapide en ligne droite et trop lent dans les virages rapides. Les virages lents sont au niveau de VER.
  - Le calibrage par temps de secteur a compensé un manque d'adhérence à haute vitesse (ClA 3,22, trop faible) par une traînée faible (CdA 1,02).
  - Les marges empilées (mu −4 % pour la ligne, friction_margin 0,92 dans le MPC) coûtent environ 10 % d'adhérence en virage.
- **Prochaine amélioration (la plus rentable)** :
  - recalibrer (mu, ClA, CdA, puissance) sur la trace de vitesse complète : V max et V min des virages rapides, pas seulement les secteurs ;
  - modéliser la sensibilité de l'adhérence à la charge (mu_load_sens), absente de vehicle_model.cpp ;
  - puis refaire la ligne et l'hybride. On attend un gain de 1 à 1,5 s.

## 26. Recalage sur la trace de vitesse (22/12, ~06h)
- `scripts/fit_speed_trace.py` : régression a_y(v) aux minima de VER → mu 2,748, ClA 2,673 ; V max → CdA 1,196.
  - Fichier : `src/f1_dynamics/config/f1_monza_speedfit.yaml`.
- OCP unifié, mu −4 % (data/params_speedfit96.yaml) : transitoire 75,74 s, ligne 76,68 s, secteurs −0,70 / −0,43 / −0,29 s.
  - Ligne : `src/f1_track/data/raceline_mintime_speedfit96.csv`.
- RESTE (dans l'ordre) :
  1. tune_hybrid.py et final_comparison.py avec la ligne et les paramètres speedfit (F1Env(params=vehicle_params(<speedfit yaml>)), LINE=speedfit96) ;
  2. twin.launch dyn_params:=f1_monza_speedfit.yaml ; controller_mpc.yaml : vehicle mu/cla/cda speedfit + ligne speedfit96 ; validation de 4 tours en direct ;
  3. rapport final : README et doc. Le gain vient de l'optimisation par zone, pas du SAC ;
  4. YOLO11n, vidéo de démo.
- FAIT : hybride recalé : 79,19 → 78,23 s en simulation. **En direct : 1:18,344 / 1:18,414 / 1:18,304 / 1:18,304, 0 sortie** (VER 1:18,792).
  - Le twin utilise maintenant f1_monza_speedfit.yaml et la ligne speedfit96. La sauvegarde de l'ancienne config est dans data/controller_mpc_mintime_backup.yaml.
  - Prudence : le modèle est recalé sur les données de VER lui-même (empirique : mu 2,75, transitoires des chicanes ignorés). « Battre VER » veut dire que le jumeau calibré est un peu optimiste, pas que la voiture autonome battrait VER en réel.
  - Reste : rapport final, YOLO11n, vidéo.
- Restent : YOLO11n, vidéo de démo.

## 27. Plan d'amélioration (22/12, 08h) — demande d'Adim : « toutes les améliorations possibles, en expert »
Ordre retenu (chaque étape finie, mesurée et commitée avant la suivante) :
1. YOLO11n : voitures adverses dans Unity (Opponents.cs, F1_OPPONENTS=N, classe seg « voiture »), boîtes tirées de la segmentation, entraînement, nœud C++.
2. Robustesse avec les métriques Learn-to-Race (temps, % de tour complété, infractions, jerk) sous mu, masse et vent variés (libf1_gym, CPU).
3. Validation indépendante : modèle recalé sur VER, comparé à un autre tour ou pilote (OpenF1).
4. Fusion LiDAR + IMU : compensation de latence et de distorsion, covariance ; tour piloté sur la position estimée, écart mesuré.
5. MPCC face au MPC sur les mêmes tours.
6. Réalisme : la sensibilité à la charge passe avant la température pneus (plus d'effet sur 1 tour de qualif). L'ERS est déjà dans f1_dynamics.
7. HUD Unity : delta VER et secteurs en direct.
8. Dépôt : CI GitHub Actions (colcon test), installation reproductible. Mise en ligne à confirmer avec Adim.
9. Course : fantôme VER, puis adversaires sans contact.
Retiré : MATLAB (licence non confirmée, aucun apport technique face aux tests C++).

**Incident 07:33** : une mise à jour automatique a installé les bibliothèques NVIDIA 580.196 alors que le module noyau est en 580.178.
- Conséquence : NVML mismatch, Unity ne démarre plus (« Failed to initialize unity graphics ») et CUDA est indisponible.
- Remède : **redémarrage du PC** (à faire par Adim).
- Pendant ce temps, travailler sur ce qui tourne sur CPU : robustesse et validation.

## 28. Robustesse (scripts/robustness.py, métriques Learn-to-Race)
- libf1_gym : `f1g_perturb` perturbe le véhicule simulé seul (mu, masse, CdA, ClA, vent) ; le MPC garde son modèle nominal.
  - Vent réel ajouté à vehicle_model : vitesse air = vx − projection du vent ; défaut 0, donc rien ne change pour le jumeau.
  - Bug corrigé : les perturbations se cumulaient.
- **Constat : le réglage du 1:18,30 est sur-ajusté.**
  - Il sort de piste avec adhérence −5 %, masse +25 kg, appui −5 % ou vent 5 m/s (Rettifilo surtout).
  - Monte-Carlo : 2 tours complets sur 40.
  - Réglage sauvegardé dans data/controller_mpc_fragile_7830.yaml.
- Correctif en cours : `tune_hybrid.py --robust`, objectif pire cas sur 9 véhicules perturbés (log_run/tune_robust.log).

## 29. Validation indépendante (scripts/validate_model.py, docs/validation_independante.md)
- Tours non utilisés pour le calage (OpenF1) : VER 2e tour 78,923, NOR 78,869, LEC 79,007.
  - `fetch_openf1.py` accepte maintenant DRIVER, RANK et OUT.
- Écarts de V min (modèle − pilote) : **même motif sur les 4 tours**.
  - Rettifilo −14/−16, Lesmo 2 −20/−25, Parabolica +11/+14 ; les autres virages à ±5 km/h.
  - La dispersion entre pilotes (≤ 5 km/h) est plus petite que l'écart modèle–pilote. Le modèle n'est donc pas sur-ajusté au tour de VER, mais il a un biais structurel par virage (ligne et transitoires).
  - RMSE vitesse 15-21 km/h.
- **La séparation mu / ClA n'est pas identifiable** par la régression à 6 virages (LEC donne mu 8,9 et ClA négatif).
  - Seule CdA est stable (1,20-1,22).
  - À faire : fixer ClA sur une valeur publiée (configuration Monza à faible appui) et ajuster mu seul ; ou ajuster sur toute la trace par OCP.
- **Réglage robuste** (150 essais, pire cas sur 9 variantes) : nominal 80,23 s.
  - Passe −5 % d'adhérence, +25 kg, −5 % d'appui, +5 % de traînée et le vent 5 m/s dans 4 directions.
  - Échoue à −10 % d'adhérence. Monte-Carlo : 26/40 tours complets (médiane 80,44 s), contre 2/40 pour le réglage « qualif » à 78,23 s.
- Deux profils : `controller_mpc_qualif.yaml` (78,2 s, fragile) et `controller_mpc_robust.yaml` (80,2 s), qui est aussi le défaut `controller_mpc.yaml`.
- Prochaine étape pour le robuste : estimation en ligne de l'adhérence (glissement, résidu de l'EKF) pour adapter friction_margin. Les échecs restants sont au freinage du Rettifilo (16 % du tour).
- **Validation en direct du profil robuste : à faire après le redémarrage du PC.**
- Essai d'un gouverneur d'adhérence sur la dérive |beta| (MpcParams::slip_*, f1g_set_slip) : **négatif**.
  - Abaisser brusquement la vitesse visée en pleine glisse fait freiner et déstabilise la voiture ; même le cas nominal sort.
  - Désactivé par défaut (slip_beta_max 0), le comportement reste inchangé.
  - Piste plus prometteuse : apprentissage tour à tour des échelles par zone (ILC) et estimation de mu par résidu de l'EKF, appliquée seulement à l'horizon de prévision.

## 30. Séparation appui / adhérence (scripts/fit_grip_envelope.py, docs/enveloppe_adherence.png)
- Enveloppe a_y(v) sur la trajectoire réelle (x, y lissés → courbure), 4 tours, quantile 95 % par tranche de 6 m/s.
  - Ajustement limité aux virages à la limite : 70-130 et 180-255 km/h.
- **Résultat : mu 3,13, ClA 2,03.** En retirant une tranche à la fois : mu 2,88-3,36, ClA 1,66-3,03.
- Modèle actuel (mu 2,75, ClA 2,67) : adhérence à basse vitesse ~10 % sous la mesure (31 contre 34 m/s² à 100 km/h), ~2 % sous à 220 km/h.
  - Cela explique le biais de −14 km/h au Rettifilo et à la Roggia (§29).
- Conclusion : Monza (faible appui, peu de virages rapides) sépare mal ClA ; mu est mieux contraint (≈ 2,9-3,1).
- Recommandation : mu ≈ 2,95 avec ClA ≈ 2,3, CdA 1,20 ; puis refaire OCP, réglage robuste et validation en direct. Non fait ici, pour garder des chiffres cohérents avec les essais en direct.

## 31. Reprise après redémarrage (22/12, 10h10 heure de Tunis)
1. `nvidia-smi` doit répondre ; sinon `sudo apt install --reinstall nvidia-driver-580` (Adim).
2. Lancer ros_tcp_endpoint et `ros2 launch f1_bringup twin.launch.py` (profil robuste par défaut), puis Unity avec `F1_OPPONENTS=0`.
   - Valider 4 tours du profil robuste en direct. Le profil qualif : `ctrl_params:=.../controller_mpc_qualif.yaml`.
3. YOLO11n :
   - relancer Unity avec `F1_OPPONENTS=3` ;
   - vérifier que les adversaires sont visibles et ont la classe seg « voiture » ;
   - enregistrer avec record_vision ; tirer les boîtes des composantes « voiture » qui ne touchent pas le bas de l'image (voiture ego) ;
   - entraîner YOLO11n (pip ultralytics), export ONNX, nœud C++ dans f1_perception.
4. Vidéo de démo (enregistrement écran Unity + RViz), puis mise à jour du rapport avec les tours en direct.
5. Ensuite : recalage mu 2,95 / ClA 2,3 (§30) ; fusion LiDAR + IMU ; tour sur la position estimée ; MPCC ; HUD.

## 32. Essai de correction de l'adhérence (22/12, 12h)
- Paramètres de l'enveloppe : mu 3,13, ClA 2,03, CdA 1,204 ; bscale·mu et tscale·mu conservés.
  - Fichiers : f1_monza_envelope.yaml, data/params_envelope96.yaml.
- OCP : 76,03 s (transitoire 75,23) ; ligne raceline_mintime_envelope96.csv.
- Validation (docs/validation_envelope.txt), écarts de V min :
  - Rettifilo −14 → −8, Lesmo 2 −21 → −8 ;
  - **mais** Roggia −2 → −23, Ascari et Lesmo 1 désormais positifs, Parabolica inchangée (+13) ;
  - erreur moyenne |V min| 8,7 → 10,2 km/h, RMSE inchangée (~21) ;
  - tour théorique encore plus optimiste (−2,8 s contre VER).
- **Conclusion : correction non retenue** (fidélité globale non améliorée). Le modèle de référence reste speedfit.
  - Le biais restant vient surtout de la ligne et des transitoires, pas du niveau d'adhérence.

## 33. Phase 1 / phase 2 (décision d'Adim, 22/12 12h30)
- **Phase 1** (en cours) :
  - MPC robuste ;
  - essai en direct du profil robuste : 1:20,215 / 1:20,226 / 1:20,226, 0 sortie, avec la même CPU partagée par le réglage ;
  - fusion LiDAR + IMU et tour piloté par l'EKF seul ;
  - rapport, démo filmée, dépôt prêt en local.
  - Le 1:18,30 utilisait l'état exact du simulateur (le contrôleur lit `vehicle_state` publié par f1_dynamics).
- **Phase 2** (plus tard) : réentraînement de l'IA d'imitation, MPCC, ERS, télémétrie/HUD Unity, YOLO. Pas de nouvelles voitures.

## 34. Tour piloté sur l'état estimé (EKF), 22/12 12h50
- controller_node : paramètre `state_source` = sim (défaut) | ekf.
  - En mode ekf : pose, vx, vy et r viennent de localization/odom ; seul le braquage vient du capteur de direction (vehicle_state).
  - Config : controller_mpc_robust_ekf.yaml.
- **Direct, EKF IMU + GNSS RTK + vitesse roue : 1:20,341 / 1:20,351 / 1:20,360, 0 sortie de piste.**
  - Sur l'état exact : 1:20,22, soit un coût de l'estimation de +0,13 s par tour.
  - Erreur de position de l'EKF pendant la conduite : moyenne 10,4 cm, RMS 16,4 cm, max 1,32 m.
- À faire ensuite : GPS coupé en plein tour avec relais LiDAR (démo filmée), puis réglage aéro par optimiseur, puis hybride MPC + RL avec comparaison.

## 35. Profil « sûr » (réglage pire cas élargi : −10 % d'adhérence et cas combinés, 120 essais)
- controller_mpc_sur.yaml : nominal 81,82 s ; tient −10 % d'adhérence (81,97 s).
- Tirages de test distincts du réglage (seeds 7 et 11) : **36/40 tours bouclés** à chaque fois, médiane 82,0 s.
- Front de Pareto vitesse/fiabilité, sur le modèle speedfit :
  - qualif : 78,2 s, 2/40 ;
  - robuste : 80,2 s, 26/40, profil par défaut, validé en direct à 1:20,22 ;
  - sûr : 81,8 s, 36/40.

## 36. GPS coupé en roulant, relais LiDAR (22/12 13h30)
- EKF : `use_gnss` et `use_lidar` sont relus à chaque mesure, donc modifiables en roulant.
  - Commande : `ros2 param set /ekf_localization use_gnss false|true`. Le dashboard s'appuie dessus.
- lidar_localizer : historique d'odométrie vidé si le temps recule (redémarrage de la simulation).
  - Cause du 1er échec : prior périmé → divergence de 155 m. Le PC était aussi chargé.
- **Direct, contrôleur sur l'EKF, GPS coupé après le tour 1 : 1:20,331 / 1:20,351 / 1:20,351 / 1:20,331, 0 sortie.**
  - Erreur de position avec GPS : 10 cm en moyenne ; sans GPS (LiDAR + IMU) : 26,5 cm, RMS 33 cm, max 2,26 m.
  - Le temps au tour ne change pas sans GPS.
- Plan validé par Adim, dans l'ordre : sélecteur de mode (/controller driving_mode…), réglage voiture par optimiseur, MPC adaptatif (apprentissage de l'écart modèle–voiture + estimation de mu), comparaison avec la correction RL, sécurité (surveillance localisation et capteurs → ralentir puis arrêt contrôlé), Docker, MPCC.

## 37. Sélecteur de mode de conduite (22/12 14h)
- /controller : paramètre `driving_mode` (string), appliqué au prochain passage de la ligne. Un mode inconnu est refusé.
  - `driving_mode_active` (string) ; topic `controller/driving_mode_active` (std_msgs/String, transient local).
  - `driving_modes_available` (string[]) = mpc_qualif, mpc_robust, mpc_safe ; « imitation » si `modes.imitation_onnx` est défini, « hybrid » à venir.
  - Profils : `modes.<nom>` = [fm, q_ey, accel_gain, brake_preview, stiffness_scale, zones×6] dans les YAML du contrôleur.
- Direct sur EKF :
  - robuste → sûr : 1:22,02 / 1:21,99, 0 sortie ;
  - robuste → qualif : 1:18,56 / 1:18,64, 0 sortie (essai précédent).
- Fiabilité de la localisation :
  - lidar_localizer vide son historique si le temps recule ou fait un saut de plus d'1 s ;
  - l'EKF rejette un recalage LiDAR à plus de `lidar_gate_m` (3 m) et publie `localization/lidar_rejects`.
  - Cause traitée : un départ raté (prior périmé quand le jumeau est relancé avec le localisateur déjà lancé).

## 38. Réglage aileron par optimiseur (scripts/optimize_setup.py, docs/reglage_aileron.png)
- Niveau d'aileron w ∈ [−15 %, +30 %] d'appui autour du réglage calibré, fixe pendant le tour.
  - Compromis borné : chaque N d'appui ajouté coûte 1/1,8 N de traînée (efficacité marginale 1,8).
  - Évaluation par QSS (avec ERS) sur la ligne speedfit96.
- Résultat :
  - le temps décroît de façon monotone quand on enlève de l'appui ; **optimum en butée basse (−15 % : ClA 2,27, CdA 0,973), soit −0,37 s en QSS**, V max 368 km/h (VER 348) ;
  - +30 % d'appui coûte +1,45 s.
  - Conforme à la pratique réelle : à Monza, on court avec l'appui minimal.
- Limites :
  - le QSS ne modélise ni l'équilibre avant/arrière ni la répartition de freinage. Ces deux réglages restent à évaluer avec le modèle dynamique (f1_gym), ce qui demande une API pour les changer ;
  - le gain est à confirmer par OCP + réglage robuste du MPC pour ce réglage, non fait.
- Moins d'appui veut aussi dire moins de marge en virage rapide : à vérifier avec robustness.py avant d'adopter ce réglage.

## 39. Surveillance de sécurité (mode EKF)
- L'EKF publie `localization/fix_age` (Float64) : l'âge du dernier recalage absolu, GNSS ou LiDAR.
- Le contrôleur publie `controller/safety_state` (String, transient local) :
  - OK ;
  - DEGRADE si fix_age > 1 s ou EKF muet depuis plus de 0,1 s : plus d'accélération, la voiture garde sa trajectoire ;
  - ARRET si fix_age > 3 s ou EKF muet depuis plus de 0,5 s : freinage contrôlé à −0,4 jusqu'à l'arrêt, puis −1. Verrouillé ; un nouveau `driving_mode` réarme.
  - Paramètres : safety.degrade_fix_age, safety.stop_fix_age.
- Essai en direct : GNSS et LiDAR coupés à 114 km/h → DEGRADE après 0,8 s, ARRET après 2,8 s, voiture arrêtée sur la piste, 0 sortie.
- GNSS seul coupé : le LiDAR continue de recaler, donc OK (§36).

## 40. MPC adaptatif tour après tour (scripts/adaptive_laps.py ; docs/mpc_adaptatif*.txt)
- Règle : échelles de vitesse par zone ajustées après chaque tour.
  - −4 % dans la zone d'une sortie, puis la zone est gelée ; −1 % si |ey| > 2,5 m ; +0,5 % si |ey| < 1,5 m.
- **Départ « qualif »** : apprend vite mais avec des sorties pendant l'apprentissage.
  - Masse +25 kg + vent : 1er tour propre au 3e, puis 79,35 s (robuste fixe : 80,51 ; sûr : 82,05), 2 sorties sur 12 tours.
  - Appui −5 % / mu −3 % : 79,28 s (robuste 80,26), 5 sorties sur 12.
  - mu −10 % : 81,72 s au mieux, 9 sorties sur 12, au niveau du profil sûr (81,97).
  - mu −5 % : oscille, dernier tour en sortie.
- **Départ « sûr »** : 0 sortie sur 60 tours, mais gain quasi nul en 12 tours (81,75-82,1), car le critère « zone propre » (|ey| < 1,5 m) est rarement atteint avec ce profil.
- Conclusion :
  - l'adaptation par zone rattrape 1 s sur les profils fixes une fois apprise, mais elle n'est pas sûre pendant l'apprentissage ;
  - prochaine étape (phase 2) : apprentissage de l'écart de modèle (GP sur les résidus de dynamique, type BayesRace) avec estimation de mu, pour adapter le modèle du MPC et non plus seulement la vitesse visée.
- **Règle d'exploitation** : n'arrêter que les PID que j'ai lancés, jamais `pkill -f` par nom de nœud. Le fil du dashboard fait tourner ses propres jumeaux.
- Dockerfile + .dockerignore (ros:humble, ONNX Runtime, build Release, jumeau headless). **Non testé ici : Docker n'est pas installé sur le PC.** Section Docker ajoutée au README.

## 41. Équilibre aéro et répartition de freinage (scripts/optimize_balance.py, docs/equilibre_freinage.*)
- `f1g_set_setup(h, [aero_balance_front, brake_bias_front])` règle la voiture du gym ; le MPC reçoit le même équilibre.
- Balayage 7×7 (équilibre 0,36-0,48, freinage 0,52-0,64), MPC robuste, 4 tours : nominal, mu −5 %, +25 kg + vent, appui −5 %.
- **Équilibre aéro : compromis vitesse/stabilité net.**
  - 0,36 → 80,31 s, 0,42 → 80,23 s, 0,46 → 80,16-80,22 s.
  - Au-delà de 0,42, la voiture devient survireuse et les tours perturbés sortent : 3/4 à 0,44, 1-2/4 à 0,46, 0-1/4 à 0,48.
- **Répartition de freinage : effet négligeable** (±0,02 s), car le MPC robuste ne freine pas à la limite du blocage d'un essieu.
- Meilleur réglage robuste : 0,42 / 0,52, 80,22 s (−0,01 s). **Réglage actuel 0,42 / 0,58 conservé** : il est déjà optimal.

## 42. Suite immédiate (22/12 14h10) : MPCC par étapes autonomes
1. Prototype hors ligne `scripts/mpcc_proto.py` (CasADi, modèle bicyclette dynamique en coordonnées de Frenet).
   - Coût : −progression + erreurs de contouring et de lag ; contraintes de piste |ey| ≤ demi-largeur − marge ; horizon 30, dt 0,05.
   - Simulé en boucle fermée sur libf1_gym (step avec action directe) : temps au tour et sorties, sur les mêmes tirages que robustness.py.
2. Comparer au MPC robuste et sûr. Ne passer au C++ que si le prototype tient la piste.
3. Nœud C++ seulement ensuite (mode `mpcc` dans driving_modes_available). Le MPC robuste reste le défaut.
- En parallèle : l'IA d'imitation réentraînée sur le MPC robuste (log_run/train_bc_robust.log → models/policy_bc_robust.onnx).
  - Puis comparaison MPC / imitation / adaptatif, et ajout du mode « imitation » (paramètre `modes.imitation_onnx`).

## 43. Comparaison des pilotes, mêmes tirages (scripts/compare_drivers.py, docs/comparaison_pilotes.txt, graine 7)
- MPC robuste : 80,230 s ; Monte-Carlo 29/40, médiane 80,43 s.
- MPC sûr : 81,820 s ; 38/40, médiane 81,99 s.
- **IA d'imitation** (clone DAgger du MPC robuste, models/policy_bc_robust.onnx, 36→256³→2) : **80,030 s, plus rapide que son expert de 0,2 s** ; mais seulement **18/40** sous perturbations.
  - Elle n'a vu que la voiture nominale ; robustesse à apprendre par DAgger sur des véhicules perturbés (randomisation de domaine).
- Mode « imitation » activable : `modes.imitation_onnx: <chemin>/models/policy_bc_robust.onnx` dans le YAML du contrôleur. Pas encore validé en direct.

## 44. Image qui vibre dans Unity (corrigé, 22/12 15h)
- Mesure côté ROS : /vehicle_state régulier (10,0 ms ± 0,8), un seul publieur. Le volant fait de petites corrections (0,17° en moyenne), invisibles à l'écran : la voiture ne vibre pas physiquement.
- Cause, à l'affichage :
  - Unity reçoit /odom par TCP en paquets irréguliers. La voiture suivait la dernière pose reçue avec un filtre exponentiel, et la caméra suivait la voiture avec un second filtre.
  - À 85 m/s, le retard variable entre la voiture et la caméra faisait trembler toute l'image.
- Correction (TwinBootstrap.cs) :
  - poses tamponnées avec leur horodatage de simulation ; rendu interpolé 40 ms en arrière, avec une horloge d'affichage recalée doucement ;
  - caméra rigidement liée à la voiture ;
  - braquage visuel des roues lissé (8/s).
  - Capteurs non touchés : ils utilisent toujours la pose exacte, ExactPos.
- Unity et ros_tcp_endpoint relancés.

## 45. Pause du 22/12, 15h05 : point de reprise
- Version stable taguée `v1.0-stable` : MPC robuste par défaut, EKF, coupure GPS, modes, sécurité, Unity sans vibration.
- MPCC (scripts/mpcc_proto.py, non intégré) :
  - variables utiles : TMAX, MU_MARGIN=0,95 ; couloir borné à ±4,5 m, repli sûr en cas d'échec d'IPOPT ;
  - dernier essai : reste sur la piste (|ey| max 1,0 m), mais l'épisode s'arrête à 888 m avec 14 échecs d'IPOPT ;
  - à diagnostiquer d'abord : progression bloquée ou vitesse effondrée ? Ajouter un log de vx et de la raison d'arrêt ;
  - ensuite : poids de progression, horizon, max_iter ; 135-440 ms par résolution, donc C++/acados nécessaire pour le temps réel.
- À faire ensuite : imitation entraînée par DAgger sur des véhicules perturbés ; démo filmée quand Adim le demande.

## 46. MPCC : prototype qui boucle le tour (scripts/mpcc_proto.py, mpcc_robust.py, docs/mpcc_robustesse.txt)
- Deux corrections décisives :
  1. contrainte terminale souple : vx_N ≤ v de la ligne optimale ; l'horizon de 2 s est plus court que le freinage de 340 à 80 km/h ;
  2. **dérives bornées** (|α_r| ≤ AMAX, |α_f| ≤ 1,2 AMAX). Sans elles, le MPCC planifiait au-delà du pic de Pacejka et la voiture partait en tête-à-queue à la Variante del Rettifilo.
- IPOPT en Maximum_Iterations : l'itéré sous-optimal est appliqué (esprit RTI) ; repli sûr seulement en cas de vrai échec.
- Résultats :

| Condition | MPC robuste | MPCC (mu 0,95, AMAX 0,13) |
|---|---|---|
| Nominal | 80,23 s | 81,07 s (81,00 avec mu 1,0, AMAX 0,10) |
| mu −5 % | 80,27 s | 81,42 s |
| mu −10 % | sortie | sortie à 951 m |
| +25 kg et vent 5 m/s | 80,51 s | 80,79 s |
| appui −5 % et mu −3 % | 80,26 s | 81,52 s |

- Conclusion :
  - le MPCC tient la piste (|ey| ≤ 4,6 m), mais il est **0,3 à 1,2 s plus lent** que le MPC robuste réglé, sans gain de robustesse ;
  - 260-280 ms par résolution en Python, contre 50 ms pour le temps réel.
- **Pas de portage C++** (règle : seulement s'il fait mieux). Pistes : acados SQP-RTI, horizon plus long avec un pas variable, poids de progression.

## 47. Imitation avec randomisation de domaine (RAND=1 dans train_bc.py ; models/policy_bc_dr.onnx ; docs/comparaison_imitation_dr.txt)
- Un véhicule tiré au hasard par épisode de collecte et de DAgger : mu 0,90-1,03, masse +0-4 %, CdA ±, ClA ±5 %, vent ≤ 6 m/s. Expert : MPC robuste.
- Mêmes 40 tirages (graine 7) que §43 :
  - imitation nominale : 80,03 s, 18/40 ;
  - **imitation randomisée : 80,31 s, 25/40, médiane 80,46 s** ;
  - MPC robuste : 80,23 s, 29/40 ; MPC sûr : 81,82 s, 38/40.
- La randomisation gagne +7 tours finis et coûte 0,28 s. L'IA reste un peu moins robuste que son expert, car elle ne fait qu'imiter un MPC qui ne connaît pas non plus le véhicule.

## 48. Ailerons −15 % : NON confirmé par l'OCP dynamique
- Paramètres : data/params_wing85_96.yaml et f1_dynamics/config/f1_monza_wing85.yaml (ClA ×0,85, CdA −0,15·ClA/1,8).
- OCP tour complet (homotopie depuis speedfit96) : **ligne 79,12 s, contre 76,68 s avec le réglage actuel, soit +2,4 s**.
  - S1 −0,64 s (moins de traînée), S2 +1,48 s (Lesmo, Ascari), S3 +0,23 s par rapport à VER.
  - Ligne : data/raceline_mintime_wing85_96.csv.
- Le QSS (−0,37 s) surestimait le gain : il ignore la dynamique de lacet et l'adhérence combinée. Avec le modèle complet, la perte d'appui coûte plus en virage rapide que la traînée gagnée en ligne droite.
- Réserve : NLP non convexe, un optimum local reste possible. Non relancé.
- **Réglage actuel conservé.**

## 49. Hybride MPC + adhérence apprise en ligne (mode `mpc_hybrid`)
- Mpc::compute, si `mu_est` : moindres carrés récursifs (oubli 0,995) sur la force latérale mesurée.
  - Fy = m·(v̇y + vx·r) = mu·φ, avec φ = Fz,f·Pac(αf)·cos δ + Fz,r·Pac(αr).
  - Mise à jour seulement si |ay| > 12 m/s² et |ax| < 8 m/s².
  - mu_estimé/mu_modèle borné à [0,85 ; 1,02] → vitesse visée × sqrt(ratio).
- Gym : f1g_set_adapt(h, [actif, oubli, plancher, plafond]), f1g_mu_ratio(h).
- **Mêmes 40 tirages (graine 7), docs/comparaison_hybride.txt :**

| Pilote | Nominal | Tours finis | Médiane |
|---|---|---|---|
| MPC robuste | 80,23 s | 29/40 | 80,43 s |
| **MPC robuste + mu appris (hybride)** | **80,43 s** | **37/40** | **81,13 s** |
| MPC sûr | 81,82 s | 38/40 | 81,99 s |
| MPC sûr + mu appris | 82,10 s | 40/40 | 83,02 s |
| MPC qualif + mu appris | 78,42 s | 8/40 | — |
| Imitation randomisée | 80,31 s | 25/40 | 80,46 s |

- L'hybride a presque la fiabilité du profil sûr (37 contre 38/40) tout en restant 0,9 s plus rapide en médiane. C'est **le meilleur compromis**.
- Contrôleur : mode `mpc_hybrid` (profil robuste + mu_est), ajouté automatiquement à driving_modes_available ; topic `controller/mu_ratio` (Float64, 10 Hz).
- **En direct (sim exacte) : passage robuste → hybride ; 1:20,439 et 1:20,499, 0 sortie, mu_ratio 0,991.**

## 50. Rangement (23/12) : archive/ (git mv, tag avant-rangement)
- Déplacés : CARLA, SAC, réglages et lignes rejetés. Voir archive/README.md.
- Gardés, car encore utilisés : configs qualif/sûr (dashboard), policy_bc.onnx (test), f1_monza*.yaml (scripts, tests), Monza.csv (build_monza_data), Opponents.cs (désactivé, F1_OPPONENTS=0).
- Compilation OK ; 32 tests, 0 échec. Retour arrière : git checkout avant-rangement.
- Code mort retiré : gouverneur de dérive (mpc, f1g_set_slip, robustness.py), Opponents.cs (archive/unity/). 32 tests OK, aucune erreur de compilation Unity. Pas de LICENSE : à choisir par Adim avant toute publication.

## 51. Hybride sur état EKF : estimation stabilisée (constat du fil du dashboard)
- Cause du constat (mu_ratio instable sur EKF, écart-type 0,051, 11 % du temps au plancher) :
  - l'estimateur dérivait vy, alors que l'EKF a un bruit de 0,10 m/s sur vy (mesuré) ;
  - les mises à jour asynchrones de l'état entre deux ticks du contrôleur s'y ajoutaient.
- Correction :
  - ay ≈ vx·r (régime établi), sans dérivée de vy ;
  - ax filtré (constante d'environ 0,2 s).
- **En direct sur EKF** : mu_ratio moyen 0,997, écart-type 0,018 (contre 0,051), 0 % au plancher, 16 % au plafond ; tour 1:20,359, 0 sortie.
- Gym : f1g_set_noise(h, [σvx, σvy, biais vx, σr]) ; compare_drivers.py avec EKF=1 utilise les bruits mesurés (0,022 / 0,104 / 0,152 / 0,002).
- **40 tirages, graine 7 :**

| Pilote | État exact | État bruité comme l'EKF |
|---|---|---|
| MPC robuste | 29/40 | 29/40 (80,37 s) |
| Hybride v2 | 35/40, 80,77 s | 35/40, 80,96 s, médiane 81,73 s |
| MPC sûr | 38/40 | 38/40, médiane 82,13 s |

  - Le 37/40 de §49 venait de l'état exact, avec la v1 (dérivée de vy). Il est remplacé par 35/40.
- **PID** : le SIGTERM du jumeau isolé du dashboard venait de moi, avec un `pgrep -f` sur le chemin d'installation. Désormais, je n'arrête que les enfants de mon launch (`pgrep -P <pid_launch>`).

## 52. Plans de démo (23/12, 03h20)
- Lancer Unity avec `F1_DEMO=1` : vue Game agrandie, sans bandeau ROS (Assets/Editor/DemoView.cs, TwinBootstrap.cs). Sans la variable, la vue Game redevient normale.
- Enregistrement continu de 3 minutes (ffmpeg x11grab, recadré sur la vue de jeu, mis à l'échelle en 1920×1080, 30 i/s) : demo_clips/raw.mp4 (hors git).
- Mode mpc_hybrid sur EKF ; GNSS coupé de s=306 à 1 615 m. Tours 1:20,469 (avec la coupure) et 1:20,389, 0 sortie.
- Plans (demo_clips/, versions web légères dans demo_clips/web/) : 01 ligne droite, 02 première chicane, 03 Ascari, 04 Parabolica, 05 GPS coupé.
- Application.runInBackground = true : LiDAR à 8,6-9,4 Hz que la fenêtre soit au premier plan ou non.
