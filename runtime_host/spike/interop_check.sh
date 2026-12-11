#!/usr/bin/env bash
# Phase 0 spike, Jazzy -> Humble: runs in the Humble image and checks that every type Isaac's bundled Jazzy
# rclpy publishes arrives, with its rate. Writes /out/interop.txt.
source /opt/ros/humble/setup.bash   # before set -u: setup.bash reads unset AMENT_* variables
set -u
cam=${INTEROP_CAM:-cam0_front}
out=/out/interop${SUFFIX:-}.txt
{
  echo "# $(date -Is) ROS_DISTRO=$ROS_DISTRO RMW=$RMW_IMPLEMENTATION ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
  echo "## topic list"
  timeout 30 ros2 topic list -t
  for t in /clock /imu/data /ground_truth/odom /$cam/image_raw /$cam/camera_info /tf /tf_static; do
    echo "## $t"
    timeout 20 ros2 topic echo --once --no-arr "$t" 2>&1 | head -12
  done
  for t in /clock /imu/data /$cam/image_raw; do
    echo "## hz $t (wall clock)"
    timeout 40 ros2 topic hz "$t" 2>&1 | tail -4
  done
} 2>&1 | tee "$out"
