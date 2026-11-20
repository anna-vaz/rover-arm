#!/usr/bin/env bash
# Step 6f (headless): build the package once, run the pick -> stow move in Gazebo, log to results/gazebo/.
#   bash /mnt/d/Projects/rover-arm/ros2/run_gazebo.sh
source /opt/ros/jazzy/setup.bash
REPO=/mnt/d/Projects/rover-arm
OUT=$REPO/results/gazebo
mkdir -p "$OUT" ~/ros2_ws/src
ln -sfn "$REPO/ros2/rover_arm_gz" ~/ros2_ws/src/rover_arm_gz
cd ~/ros2_ws && colcon build --symlink-install --packages-select rover_arm_gz > "$OUT/build.log" 2>&1 || { tail "$OUT/build.log"; exit 1; }
source ~/ros2_ws/install/setup.bash
SHARE=$(ros2 pkg prefix --share rover_arm_gz)
xacro "$SHARE/urdf/rover_arm.urdf.xacro" > "$OUT/rover_arm.urdf"
ros2 launch rover_arm_gz sim.launch.py headless:=true > "$OUT/launch.log" 2>&1 &
LAUNCH_PID=$!
timeout 200 ros2 run rover_arm_gz run_trajectory --ros-args -p use_sim_time:=true     -p output:="$OUT/gazebo_run.npz" -p waypoints:="$SHARE/waypoints.json"
kill -INT $LAUNCH_PID 2>/dev/null; sleep 5
pkill -9 -f 'gz sim|parameter_bridge|robot_state_publisher|ros2 launch rover_arm_gz' 2>/dev/null
echo "gazebo run done"
