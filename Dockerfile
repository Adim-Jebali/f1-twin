# Jumeau F1 Monza, partie ROS 2 (sans Unity) : compilation, tests et lancement headless du jumeau.
#   docker build -t f1-twin .
#   docker run --rm -it --net=host f1-twin                       # jumeau headless (MPC robuste)
#   docker run --rm f1-twin colcon test --base-paths src          # tests
# Unity (rendu, LiDAR, caméra) tourne sur l'hôte et se connecte au pont ROS-TCP (port 10000).
FROM ros:humble
SHELL ["/bin/bash", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends curl libeigen3-dev python3-pip \
      ros-humble-rclcpp-components ros-humble-nav-msgs ros-humble-ament-index-cpp && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
COPY src ./src
RUN mkdir -p third_party && curl -sL https://github.com/microsoft/onnxruntime/releases/download/v1.20.1/onnxruntime-linux-x64-1.20.1.tgz \
      | tar xz -C third_party
COPY models/*.onnx ./models/
RUN source /opt/ros/humble/setup.bash && apt-get update && rosdep install --from-paths src --ignore-src -y \
      && rm -rf /var/lib/apt/lists/* && colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release
RUN echo 'source /opt/ros/humble/setup.bash && source /ws/install/setup.bash' >> /root/.bashrc
ENTRYPOINT ["/bin/bash", "-lc", "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && exec \"$@\"", "--"]
CMD ["ros2", "launch", "f1_bringup", "twin.launch.py"]
