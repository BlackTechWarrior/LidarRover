# The rover's software stack without the rover: Nav2, slam_toolbox, twist_mux, explore_lite.
#   docker build -t rover-sim sim/            (from the repo root; ~10 min the first time)
ARG BASE=ros:jazzy-ros-base
FROM ${BASE}
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-twist-mux \
      ros-jazzy-vision-msgs ros-jazzy-rosbridge-server ros-jazzy-joy python3-psutil python3-serial \
      python3-colcon-common-extensions git build-essential \
    && rm -rf /var/lib/apt/lists/*
# explore_lite (auto-map), the same source the Pi has in ~/ros2_ws
RUN git clone --depth 1 -b main https://github.com/robo-friends/m-explore-ros2.git /opt/explore_ws/src/m-explore-ros2 \
    && cd /opt/explore_ws && . /opt/ros/jazzy/setup.sh \
    && colcon build --packages-select explore_lite_msgs explore_lite --cmake-args -DCMAKE_BUILD_TYPE=Release
