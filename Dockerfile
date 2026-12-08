# syntax=docker/dockerfile:1

# --- Stage 1: just the package.xml manifests -------------------------------
# rosdep only needs the manifests. Copying them on their own means the
# (slow) dependency-install layer below is rebuilt only when a package.xml
# changes, not on every source edit.
FROM ros:jazzy-ros-base AS manifests
COPY cyclonedds_ws/src /src
RUN test -f /src/biman/apriltag_ros/package.xml \
    || { echo "apriltag_ros submodule is empty: run 'git submodule update --init' first" >&2; exit 1; }
RUN mkdir /manifests \
 && cd /src \
 && find unitree biman -name package.xml -exec cp --parents {} /manifests \;

# --- Stage 2: the workspace image ------------------------------------------
FROM ros:jazzy-ros-base
ARG DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-colcon-common-extensions \
      ros-jazzy-rmw-cyclonedds-cpp \
      ros-jazzy-rosidl-generator-dds-idl \
      python3-av \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY --from=manifests /manifests src
# python3-av has no rosdep key, so it is installed by apt above instead.
RUN apt-get update && rosdep update --rosdistro jazzy \
 && rosdep install --from-paths src --ignore-src -y --rosdistro jazzy --skip-keys python3-av \
 && rm -rf /var/lib/apt/lists/*

COPY cyclonedds_ws/src/unitree src/unitree
COPY cyclonedds_ws/src/biman   src/biman
RUN source /opt/ros/jazzy/setup.bash && colcon build

COPY docker-env.sh /ws/env.sh
COPY docker-entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh \
 && cat >> /root/.bashrc <<'EOF'

# biman: ROS + Cyclone DDS environment (also for `docker compose exec` shells)
source /ws/env.sh
PS1='\[\e[31m\]biman~>\[\e[0m\] '
EOF

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
