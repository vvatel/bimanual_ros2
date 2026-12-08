#!/bin/bash
echo "Setup unitree ros2 environment"
# The repository root: this file's folder, wherever the repository was cloned
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
source "$REPO_DIR/cyclonedds_ws/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>
                            <NetworkInterface name="eth1" priority="default" multicast="default" />
                        </Interfaces></General></Domain></CycloneDDS>'
