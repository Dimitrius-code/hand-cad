#!/usr/bin/env bash
# Hand B in RViz testen (ROS 2 Humble oder Jazzy). Aufruf: bash teste.sh
set -e
ROS=${ROS_DISTRO:-$(ls /opt/ros 2>/dev/null | head -1)}
[ -z "$ROS" ] && { echo "Kein ROS 2 unter /opt/ros gefunden"; exit 1; }
source /opt/ros/$ROS/setup.bash
for p in robot-state-publisher joint-state-publisher-gui rviz2 xacro; do
  dpkg -s ros-$ROS-$p >/dev/null 2>&1 || echo "fehlt: sudo apt install ros-$ROS-$p"
done
WS=${WS:-$HOME/hand_ws}
mkdir -p $WS/src
rm -rf $WS/src/hand_b_description
cp -r "$(dirname "$(readlink -f "$0")")" $WS/src/hand_b_description
cd $WS
colcon build --packages-select hand_b_description
source install/setup.bash
check_urdf install/hand_b_description/share/hand_b_description/urdf/hand_b.urdf 2>/dev/null | head -3 || true
ros2 launch hand_b_description display.launch.py
