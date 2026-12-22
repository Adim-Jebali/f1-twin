# Dashboard Monza Twin

Suivi local du jumeau F1 (ROS 2) dans le navigateur : http://localhost:5180

```bash
~/Bureau/f1_dashboard/lancer.sh
```

- Le dashboard trouve seul le domaine ROS du jumeau et se rebranche quand il redémarre. Accessible depuis ce PC seulement.
- Sans jumeau, « Rejouer le dernier tour » relit le dernier tour chronométré (`enregistrements/`).
- Il ne commande pas la voiture. Il écrit seulement sur clic : GPS (`use_gnss` de `/ekf_localization`) et mode de conduite.

## D'où viennent les valeurs

| Affichage | Source |
|---|---|
| Position (flèche blanche), vitesse, g, charges | `/vehicle_state`, état exact du simulateur |
| Position EKF (cercle), erreur | `/localization/odom`, `/localization/error_m` |
| Prévision MPC, 1,5 s | recalculée ici (`core/predict.cpp`) avec le code du MPC, ses réglages lus en direct et le modèle du véhicule |
| Prévision de l'IA d'imitation | même calcul avec `models/policy_bc.onnx` (entraînée sur l'ancienne ligne de course) |
| Erreur mesurée à 1 s | position prévue une seconde plus tôt contre position réelle, moyenne des 60 dernières |
| U-Net | nœud `f1_perception`, lancé à la demande ; comparé à la segmentation exacte d'Unity |
| Verstappen | télémétrie Q3 2025 (`data/ver_monza_2025_q.csv`), 1:18,792 |
| Réglages | paramètres de `/f1_dynamics` |

Températures et usure des pneus, carburant, rapport engagé et régime moteur ne sont pas simulés : ils ne sont donc pas affichés.

## Mode de conduite

Le sélecteur s'active quand `/controller` propose les paramètres `driving_mode` (demandé), `driving_mode_active` et
`driving_modes_available` (`mpc_qualif`, `mpc_robust`, `mpc_safe`, `imitation`, `hybrid`).
