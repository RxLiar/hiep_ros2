# Source this file in every terminal before starting the corresponding process.
_WS="${HIEP_ROS2_WS:-$HOME/hiep_ros2}"

source /opt/ros/jazzy/setup.bash
if [ -f "$_WS/install/setup.bash" ]; then
    source "$_WS/install/setup.bash"
fi

export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_LOCALHOST_ONLY
# Multicast blocked on your network?  export FLEET_SERVER_IP=<server ip> before sourcing this file.
if [ -n "$FLEET_SERVER_IP" ]; then export ROS_STATIC_PEERS="$FLEET_SERVER_IP"; fi

export ROS_DOMAIN_ID=21
export AGV_ROBOT_ID=AGV001

echo "[AGV001] ROS_DOMAIN_ID=$ROS_DOMAIN_ID, AGV_ROBOT_ID=$AGV_ROBOT_ID"
