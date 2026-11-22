FROM ros:jazzy-ros-base
ARG DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-colcon-common-extensions ros-jazzy-rmw-cyclonedds-cpp \
      python3-av ros-jazzy-rosidl-generator-dds-idl \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY cyclonedds_ws/src/unitree src/unitree
COPY cyclonedds_ws/src/biman   src/biman
RUN apt-get update && rosdep update \
 && rosdep install --from-paths src --ignore-src -y --skip-keys "python3-av" \
 && rm -rf /var/lib/apt/lists/*
RUN source /opt/ros/jazzy/setup.bash && colcon build

COPY docker-entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
