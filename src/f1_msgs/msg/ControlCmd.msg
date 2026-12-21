# Commande du pilote (même interface pour pure pursuit, MPC, RL, hybride)
std_msgs/Header header
float64 steer_rate      # vitesse de braquage roue [rad/s]
float64 throttle_brake  # >0 moteur, <0 frein, [-1, 1]
