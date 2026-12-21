# Vitrine 3D Unity du twin F1 (remplace le rendu CARLA, trop lourd pour 4 Go de VRAM)

La physique F1 reste dans ROS 2 (nœud C++ `f1_dynamics`) ; Unity n'affiche que la piste et la voiture,
à la pose reçue sur `/odom` via ROS-TCP-Connector.

## Installation (une fois, par Adim : sudo + compte Unity)
1. Unity Hub (dépôt officiel) :
   wget -qO - https://hub.unity3d.com/linux/keys/public | gpg --dearmor | sudo tee /usr/share/keyrings/Unity_Technologies_ApS.gpg > /dev/null
   sudo sh -c 'echo "deb [signed-by=/usr/share/keyrings/Unity_Technologies_ApS.gpg] https://hub.unity3d.com/linux/repos/deb stable main" > /etc/apt/sources.list.d/unityhub.list'
   sudo apt update && sudo apt install unityhub
2. Ouvrir Unity Hub, se connecter (compte Unity gratuit, licence Personal), installer **Unity 2022.3 LTS** (module Linux Build Support seulement, ~5 Go ; 13 Go libres sur / au 21/12).
3. Unity Hub > Add > dossier `~/f1_twin_ws/unity/F1Twin`. Le paquet ROS-TCP-Connector est déclaré dans `Packages/manifest.json`.

## Côté ROS 2
- Paquet `ros_tcp_endpoint` (branche `main-ros2` de Unity-Technologies/ROS-TCP-Endpoint) à cloner dans `src/` puis `colcon build`.
- Lancer : `ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=127.0.0.1` + `ros2 launch f1_bringup twin.launch.py`.
- Dans Unity : Play. La scène se construit seule (`TwinBootstrap.cs`) : piste depuis `StreamingAssets/monza.csv`, vibreurs, herbe, monoplace générique (`F1CarBuilder.cs`, même géométrie que l'URDF), caméra de poursuite.

## Capteurs (à faire)
Caméra RGB, segmentation, GNSS, IMU : composants Unity simples (caméra + shader de classes, pose + bruit).
LiDAR : plugin RGL (Robotec GPU Lidar, utilisé par AWSIM, CUDA, RTX optionnel) — licence et VRAM à vérifier avant import.
