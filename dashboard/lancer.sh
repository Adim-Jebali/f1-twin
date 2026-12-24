#!/bin/bash
# Lance le dashboard : ./lancer.sh   (Ctrl+C pour arrêter ; option --sans-navigateur)
cd "$(dirname "$(readlink -f "$0")")"
# Espace de travail : F1_WS, sinon le dossier parent s'il est compilé, sinon ~/f1_twin_ws
if [ -z "$F1_WS" ]; then [ -f ../install/setup.bash ] && F1_WS=$(cd .. && pwd) || F1_WS=$HOME/f1_twin_ws; fi
export F1_WS; WS=$F1_WS
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
core/build.sh || exit 1
if [ "$1" != "--sans-navigateur" ]; then (sleep 2; xdg-open http://localhost:5180 >/dev/null 2>&1) & fi
exec python3 server.py
