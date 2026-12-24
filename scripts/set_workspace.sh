#!/bin/bash
# Écrit le chemin absolu de ce dépôt dans les configurations ROS 2 (réseaux ONNX, carte LiDAR).
# À lancer une fois après le clonage, avant colcon build.
set -e
R=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)
grep -rlE '/[^ ]*/(models|data)/[A-Za-z0-9_]+\.(onnx|pcd)' "$R"/src/f1_*/config/*.yaml | while read -r f; do
  sed -i -E "s#(: )/[^ ]*/((models|data)/[A-Za-z0-9_]+\.(onnx|pcd))#\1$R/\2#" "$f"
  echo "ok ${f#"$R"/}"
done
