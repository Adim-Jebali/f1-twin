# Results

Everything here is simulation. "Live" means the complete ROS 2 twin. "Offline" means the same C++ car model and controller called from Python. Section numbers (§) refer to [JOURNAL.md](JOURNAL.md).

## Lap time

| Run | Lap | Source |
|---|---|---|
| Verstappen, Q3 2025 | 1:18.792 | OpenF1 |
| Qualifying, live, exact state, 4 laps | 1:18.304 to 1:18.414, no off-track | §26 |
| Qualifying, live, on the EKF, 2 laps | 1:18.56 and 1:18.64, no off-track | §37 |
| Qualifying, offline | 1:18.290 | [comparaison_ver.txt](comparaison_ver.txt) |
| Robust, live, on the EKF, 3 laps | 1:20.341 to 1:20.360 | §34 |
| Robust, live, GNSS off, 4 laps | 1:20.331 to 1:20.351 | §36 |
| Adaptive, live, on the EKF | 1:20.359 | §51 |

| Sector (offline lap) | Twin | Verstappen | Gap |
|---|---|---|---|
| 1 | 25.674 s | 26.262 s | −0.588 s |
| 2 | 26.460 s | 26.483 s | −0.023 s |
| 3 | 26.156 s | 26.047 s | +0.109 s |

## Reliability

40 offline laps per mode, same random draws: grip, mass, downforce, drag and wind.

| Mode | Finished, exact state | Finished, EKF-like noise | Median lap with noise |
|---|---|---|---|
| Robust | 29 | 29 | 80.56 s |
| **Adaptive** | **35** | **35** | 81.73 s |
| Safe | 38 | 38 | 82.13 s |
| Imitation, randomized training | 25 | not measured | |
| Imitation, standard training | 18 | not measured | |

Sources: [comparaison_pilotes.txt](comparaison_pilotes.txt), [comparaison_ekf.txt](comparaison_ekf.txt), [comparaison_hybride_v2.txt](comparaison_hybride_v2.txt), [comparaison_imitation_dr.txt](comparaison_imitation_dr.txt). The qualifying mode finished 2 of 40 laps in an earlier campaign (§28).

[comparaison_hybride.txt](comparaison_hybride.txt) shows 37/40 for a first adaptive version. It relied on the exact state; the current version works on the noisy estimate and scores 35/40.

## Localization

| Case | Mean position error |
|---|---|
| EKF with GNSS, driving on it | 10.4 cm |
| GNSS off, LiDAR + IMU | 26.5 cm (max 2.26 m) |

LiDAR matching alone ranges from 2 cm below 120 km/h to 29 cm above 280 km/h, and takes 6.6 ms per scan (§21).

![LiDAR map of Monza](carte_lidar_monza.png)

## Vision

82.3% mean IoU on a part of the track not seen in training: track 99%, kerbs 95%, barriers 97%. Two rare classes are weak: secondary roads 51%, signs 0% (§23). C++ inference takes 14.4 ms per image on CPU.

## Is the car model credible?

It was compared with three laps not used for calibration: Verstappen's second lap, Norris and Leclerc. The speed error is 16 to 21 km/h RMS, and the model shows the same corner-by-corner bias against every driver ([validation_independante.md](validation_independante.md)). Tyre grip and downforce cannot be separated reliably from Monza data alone.

## What did not work

| Attempt | Outcome |
|---|---|
| Reinforcement learning (SAC) started from the cloned policy | Stable, no gain over the MPC |
| MPCC (nonlinear contouring control) | 81.0 s, slower than the MPC, and about 270 ms per solve in Python |
| 15% less wing | Predicted faster by the simple model, 2.4 s slower with the full optimal control |
| New grip envelope | Corner speeds became less accurate |
| Slip-based speed governor | Destabilized the car, even in nominal conditions |
| CARLA as the 3D world | Replaced by Unity |

The code is in [`archive/`](../archive) or in the history.
