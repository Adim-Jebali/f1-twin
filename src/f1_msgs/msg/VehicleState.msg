# État du modèle dynamique F1 (repère map, unités SI)
std_msgs/Header header
float64 x          # position [m]
float64 y
float64 psi        # cap [rad]
float64 vx         # vitesse longitudinale, repère véhicule [m/s]
float64 vy         # vitesse latérale [m/s]
float64 r          # vitesse de lacet [rad/s]
float64 delta      # angle de braquage roue [rad]
float64 ax         # accélération longitudinale [m/s^2]
float64 ay         # accélération latérale [m/s^2]
float64 throttle_brake  # commande appliquée, [-1, 1]
float64 fz_front   # charges verticales essieux [N]
float64 fz_rear
