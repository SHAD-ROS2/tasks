FROM ros:jazzy-ros-base-noble@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential cmake python3-colcon-common-extensions python3-matplotlib \
    ros-jazzy-gz-ros2-control ros-jazzy-joint-state-broadcaster \
    ros-jazzy-joint-trajectory-controller ros-jazzy-mujoco-ros2-control \
    ros-jazzy-robot-state-publisher ros-jazzy-ros2controlcli \
    ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-sim ros-jazzy-xacro \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/elbow_ws
COPY mujoco/elbow.xml mujoco/policy.py mujoco/policy.json src/mujoco/
COPY ros2/CMakeLists.txt ros2/package.xml src/elbow_lab/
COPY ros2/config/ src/elbow_lab/config/
COPY ros2/description/ src/elbow_lab/description/
COPY ros2/launch/ src/elbow_lab/launch/
COPY ros2/scripts/ src/elbow_lab/scripts/
RUN source /opt/ros/jazzy/setup.bash && colcon build --packages-select elbow_lab \
    && source install/setup.bash && ros2 pkg prefix elbow_lab \
    && mkdir -p /work

WORKDIR /work
CMD ["sleep", "infinity"]
