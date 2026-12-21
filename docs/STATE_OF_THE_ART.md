# Dépôts de référence : idées à intégrer au jumeau F1 Monza

Ces idées sont à reprendre en s'inspirant des méthodes, avec citation. Aucun code copié sans respecter sa licence.

| Source | Idée d'excellence | Où elle s'insère chez nous | Statut |
|---|---|---|---|
| TUMFTM/global_racetrajectory_optimization (LGPL-3.0) | Temps minimal par collocation (CasADi/IPOPT), modèle bicyclette dynamique, **friction map** variable le long de la piste, contraintes d'énergie (ERS) | `scripts/mintime_segment.py`, à étendre au tour complet et à l'ERS | **Commencé** : 1re chicane, v min 74 km/h contre 73 pour VER (le QSS donnait 101) |
| TUMFTM/racetrack-database (LGPL-3.0) | Pistes réelles (ligne centrale + largeurs), conventions de format | Déjà utilisé (Monza) | Fait |
| TUMFTM/sim_vehicle_dynamics, mod_vehicle_dynamics_control | Modèle à 2 voies, dynamique des actionneurs, estimation d'état (UKF), contrôle découplé longitudinal / latéral | f1_dynamics (C++) ; nœud d'estimation d'état | À faire |
| alexliniger/MPCC (Apache-2.0) | **MPCC** : progression maximale + erreurs de contouring et de lag, contraintes de piste linéarisées, solveur temps réel | Contrôleur MPCC acados en C++ (jour 4 du plan) | À faire |
| f1tenth_gym / f1tenth_gym_ros (MIT) | Environnement **gym vectorisé** (N voitures en parallèle), reset aléatoire sur la piste, API standard | Wrapper gym autour du modèle C++ (pybind11) pour SAC/PPO | À faire |
| learn-to-race L2R (MIT) | **Protocole d'évaluation** : temps au tour, % de tour complété, infractions, mouvement anormal (jerk), comparaison à un expert | Script `evaluate.py` + tableau de bord | À faire |
| AWSIM (Apache-2.0) | Capteurs Unity sous ROS 2 (LiDAR GPU, caméra, IMU, GNSS), conventions de topics Autoware | Capteurs Unity (jour 6) | À faire |

## Ordre recommandé
1. Temps minimal sur le tour complet, avec friction map et ERS. Il servira de référence au MPCC et au RL.
2. MPCC (Liniger) suivant cette référence, en C++ avec acados.
3. Gym vectorisé de type F1TENTH, puis SAC résiduel au-dessus du MPCC.
4. Évaluation de type L2R. Tableau de bord : PlotJuggler + HUD Unity.
5. Capteurs AWSIM, puis perception (U-Net, YOLO11n, PointPillars).
