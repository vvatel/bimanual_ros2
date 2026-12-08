# Sourced by /entrypoint.sh and by every interactive shell in the container.
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Pin Cyclone DDS to the robot's interface. If that interface doesn't exist
# here, Cyclone would refuse to start, so let it pick one automatically.
BIMAN_DDS_IFACE=${DDS_IFACE:-eth1}
if [ -e "/sys/class/net/$BIMAN_DDS_IFACE" ]; then
  export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces>
  <NetworkInterface name=\"$BIMAN_DDS_IFACE\" priority=\"default\" multicast=\"default\"/>
</Interfaces></General></Domain></CycloneDDS>"
else
  unset CYCLONEDDS_URI
fi
