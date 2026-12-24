#!/bin/bash
# Compile la bibliothèque de prévision dans ce dossier. Ne modifie rien dans l'espace de travail ROS.
set -e
cd "$(dirname "$0")"
if [ -z "$F1_WS" ]; then [ -f ../../install/setup.bash ] && F1_WS=$(cd ../.. && pwd) || F1_WS=$HOME/f1_twin_ws; fi
WS=$F1_WS; S=$WS/src; O=$WS/third_party/onnxruntime-linux-x64-1.20.1
SRC="predict.cpp $S/f1_control/src/mpc.cpp $S/f1_control/src/pure_pursuit.cpp $S/f1_control/src/policy.cpp $S/f1_dynamics/src/vehicle_model.cpp"
new=1
if [ -f libf1_dash.so ]; then
  new=0
  for f in $SRC $S/f1_control/include/f1_control/*.hpp $S/f1_dynamics/include/f1_dynamics/*.hpp; do
    [ "$f" -nt libf1_dash.so ] && new=1
  done
fi
[ $new = 0 ] && exit 0
echo "Compilation du module de prévision…"
nice -n 10 g++ -std=c++17 -O2 -DNDEBUG -shared -fPIC $SRC -I$S/f1_control/include -I$S/f1_dynamics/include \
  -I/usr/include/eigen3 -I$O/include -L$O/lib -lonnxruntime -Wl,-rpath,$O/lib -o libf1_dash.tmp
mv libf1_dash.tmp libf1_dash.so
