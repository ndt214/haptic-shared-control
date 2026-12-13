#!/bin/bash
set -e
pip3 install --user pandas matplotlib
W=~/haptic_ws/src/haptic_teleop/worlds/haptic_world.world
if [ -f "$W" ] && ! grep -q gazebo_ros_state "$W"; then
  sed -i 's#  <world name="haptic_world">#  <world name="haptic_world">\n    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">\n      <ros><namespace>/</namespace></ros>\n      <update_rate>1.0</update_rate>\n    </plugin>#' "$W"
  echo "Da them plugin gazebo_ros_state vao $W"
fi
grep -q gazebo_ros_state "$W" && echo "OK: world co plugin dua xe ve vi tri dau"
mkdir -p ~/haptic_results
echo "XONG. Chay lai shared_nav.launch.py de plugin moi co hieu luc."
