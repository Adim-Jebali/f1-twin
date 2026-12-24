# Dashboard Monza Twin

Suivi local du jumeau F1 (ROS 2) dans le navigateur : http://localhost:5180

```bash
./dashboard/lancer.sh        # depuis la racine du dépôt
```

- Le dashboard trouve seul le domaine ROS du jumeau et se rebranche quand il redémarre. Accessible depuis ce PC seulement.
- Espace de travail ROS utilisé : `F1_WS` si la variable est définie, sinon la racine du dépôt si elle est compilée (`install/`), sinon `~/f1_twin_ws`.
- Sans jumeau, « Rejouer le dernier tour » relit le dernier tour chronométré (`enregistrements/`).
- Il ne commande pas la voiture. Il écrit seulement sur clic : GPS (`use_gnss` de `/ekf_localization`) et mode de conduite.

## D'où viennent les valeurs

| Affichage | Source |
|---|---|
| Position (flèche blanche), vitesse, g, charges | `/vehicle_state`, état exact du simulateur |
| Position EKF (cercle), erreur | `/localization/odom`, `/localization/error_m` |
| Prévision MPC, 1,5 s | recalculée ici (`core/predict.cpp`) avec le code du MPC, ses réglages lus en direct et le modèle du véhicule |
| Prévision de l'IA d'imitation | même calcul avec le réseau du mode imitation s'il est configuré, sinon `models/policy_bc_dr.onnx` |
| Erreur mesurée à 1 s | position prévue une seconde plus tôt contre position réelle, moyenne des 60 dernières |
| U-Net | nœud `f1_perception`, lancé à la demande ; comparé à la segmentation exacte d'Unity |
| Verstappen | télémétrie Q3 2025 (`data/ver_monza_2025_q.csv`), 1:18,792 |
| Réglages | paramètres de `/f1_dynamics` |
| Adhérence estimée | `controller/mu_ratio`, en mode hybride seulement : une estimation du contrôleur, bornée entre 85 et 102 % de l'adhérence du modèle |

Températures et usure des pneus, carburant, rapport engagé et régime moteur ne sont pas simulés : ils ne sont donc pas affichés.

## Nuage de points

L'onglet « Nuage de points » superpose trois sources, chacune avec sa case à cocher :

- le monde complet d'Unity (arbres, bâtiments, tribunes, murs, rails, routes), coloré par type d'objet. `monde3d.py` relit les mêmes fichiers qu'Unity (`monza.csv`, `monza_osm.txt`, `raceline.csv`) et répartit 5,3 millions de points sur les surfaces. **Ce ne sont pas des mesures du LiDAR.** Contrôle : 99 % des points de la carte LiDAR sont à moins de 0,65 m de ce nuage. Si `OsmBuilder.cs` ou `TrackDecor.cs` change de géométrie, `monde3d.py` doit suivre ;
- en jaune, le balayage en direct du LiDAR (`/sensors/lidar/points`), placé avec la position exacte de la voiture à l'horodatage du balayage. Au plus 12 000 points par balayage sont envoyés au navigateur ;
- en gris-bleu (masquée au départ), la carte construite avec le LiDAR (`data/monza_lidar_map.pcd`), limitée à 80 m et à 8 m de haut.

Les deux nuages fixes sont calculés une fois dans `enregistrements/` puis relus. Bâtiments, bois et routes : © contributeurs OpenStreetMap (ODbL).

L'abonnement au LiDAR n'existe que lorsque l'onglet est affiché. Si la fenêtre d'Unity est réduite, l'éditeur tombe à moins d'un balayage par seconde (environ 6 en temps normal) et la vue le signale. Le rejeu ne contient pas les balayages.

## Mode de conduite

Le sélecteur propose les modes listés par `/controller` (`driving_modes_available`). Un changement s'applique au passage de
la ligne ; d'ici là, le mode demandé est en pointillés. Les prévisions suivent le profil du mode actif. Un mode absent de
la liste (l'imitation, par exemple) reste grisé et s'active seul quand le contrôleur le propose.

## Plans vidéo

`essais/film/enregistrer.py` enregistre le flux réel du dashboard pendant que la voiture roule. `essais/film/rendre.py` le rejoue ensuite image par image dans un Firefox invisible et produit un mp4 1920x1080 à 30 images/s, avec l'interface en anglais. Le dashboard normal n'est pas modifié. Le serveur doit tourner pendant le rendu (`--dash` donne son port). Les vidéos sont dans `plans_demo/`, hors du dépôt git.
