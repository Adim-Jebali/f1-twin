#!/bin/bash
# Jumeau de test sans Unity sur un domaine ROS à part, pour essayer le dashboard sans toucher au jumeau principal.
# Usage : essais/jumeau_isole.sh start [options du simulateur, ex. -p tyre.mu:=2.61] | stop
# Puis : F1_DOMAIN=77 ROS_DOMAIN_ID=77 python3 server.py --port 5181
export ROS_DOMAIN_ID=77
R=$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)   # racine du dépôt
[ -n "$F1_WS" ] || { [ -f "$R/install/setup.bash" ] && F1_WS=$R || F1_WS=$HOME/f1_twin_ws; }
D=${TMPDIR:-/tmp}/f1_iso; I=$F1_WS/install
if [ "$1" = stop ]; then [ -f "$D/pids" ] && kill $(cat "$D/pids") 2>/dev/null; rm -f "$D/pids"; exit 0; fi
[ -f "$D/pids" ] && { echo "déjà lancé (stop d'abord)"; exit 1; }
shift; mkdir -p "$D"; source /opt/ros/humble/setup.bash; source "$I/setup.bash"
CSV=$F1_WS/src/f1_track/data/monza.csv
read X Y P < <(awk -F, 'NR==2{x=$2;y=$3} NR==3{printf "%.6f %.6f %.6f\n",x,y,atan2($3-y,$2-x)}' "$CSV")
# liens aux noms neutres : un « pkill -f controller_node » visant le jumeau principal n'arrête pas celui-ci
run() { local log=$1 exe=$2; shift 2; ln -sf "$exe" "$D/essai_${log%.log}"; setsid "$D/essai_${log%.log}" "$@" > "$D/$log" 2>&1 < /dev/null & echo $! >> "$D/pids"; }
run piste.log $I/f1_track/lib/f1_track/track_server_node --ros-args -r __node:=track_server -p track_csv:=$CSV
run dyn.log $I/f1_dynamics/lib/f1_dynamics/f1_dynamics_node --ros-args -r __node:=f1_dynamics --params-file $I/f1_dynamics/share/f1_dynamics/config/f1_monza_speedfit.yaml -p initial.x:=$X -p initial.y:=$Y -p initial.psi:=$P "$@"
run ctrl.log $I/f1_control/lib/f1_control/controller_node --ros-args -r __node:=controller --params-file $I/f1_control/share/f1_control/config/controller_mpc_robust_ekf.yaml
run capt.log $I/f1_sensors/lib/f1_sensors/proprio_sensors_node --ros-args -r __node:=proprio_sensors --params-file $I/f1_sensors/share/f1_sensors/config/proprio_sensors.yaml
run ekf.log $I/f1_localization/lib/f1_localization/ekf_node --ros-args -r __node:=ekf_localization --params-file $I/f1_localization/share/f1_localization/config/ekf.yaml
echo "jumeau isolé lancé (domaine 77), journaux dans $D"
