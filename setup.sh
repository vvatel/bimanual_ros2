#!/bin/bash
echo "Setup unitree ros2 environment"
source /opt/ros/${ROS_DISTRO}/setup.bash
source $HOME/projects/bimanual/unitree_ros2/cyclonedds_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>
                            <NetworkInterface name="eth1" priority="default" multicast="default" />
                        </Interfaces></General></Domain></CycloneDDS>'
