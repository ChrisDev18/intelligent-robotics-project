#!/usr/bin/env bash
set -e -o pipefail
mkdir -p log
# Keep validation independent of any operator's currently running ROS/Gazebo session.
export ROS_DOMAIN_ID=53 GZ_PARTITION="walking_trial_$USER"
setsid ros2 launch robot_bringup robot_in_home.launch.py humans:=true guard_walkers:=true gui:=false x_pose:=5.50 y_pose:=4.65 > log/crossing-sim.log 2>&1 &
sim=$!
setsid ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom > log/crossing-tf.log 2>&1 &
tf=$!
cleanup() {
    kill -TERM -- "-$sim" "-$tf" 2>/dev/null || true
    wait "$sim" "$tf" 2>/dev/null || true
}
trap cleanup EXIT
python3 -u tools/check_crossing.py --ros-args -p use_sim_time:=true | tee log/crossing-check.log
