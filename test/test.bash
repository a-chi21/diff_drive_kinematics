#!/bin/bash
# SPDX-FileCopyrightText: 2026 Kaifuchi Mao
# SPDX-License-Identifier: BSD-3-Clause

res=0
ng () {
    echo "NG: $1"
    res=1
}

ros2 run diff_drive_kinematics diff_drive_kinematics --ros-args \
    -p wheel_radius:=0.1 -p wheel_separation:=0.4 &
NODE_PID=$!
sleep 5

# 1. spin in place -> left -2.0, right 2.0 [rad/s]
timeout 10 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
    "{angular: {z: 1.0}}" > /dev/null &
PUB_PID=$!
out=$(timeout 10 ros2 topic echo --once /wheel_cmd std_msgs/msg/Float64MultiArray)
kill $PUB_PID 2> /dev/null
echo "$out"
echo "$out" | grep -q -- '- -2.0' || ng "wheel_cmd left"
echo "$out" | grep -q -- '^- 2.0' || ng "wheel_cmd right"

# 2. rotate both wheels 10 rad -> x = 1.0 m (radius 0.1 m)
JS='sensor_msgs/msg/JointState'
NAMES='name: [left_wheel_joint, right_wheel_joint]'
timeout 10 ros2 topic pub -t 3 /joint_states $JS "{$NAMES, position: [0.0, 0.0]}" > /dev/null
timeout 10 ros2 topic pub -t 3 /joint_states $JS "{$NAMES, position: [10.0, 10.0]}" > /dev/null
x=$(timeout 10 ros2 topic echo --once /odom nav_msgs/msg/Odometry --field pose.pose.position.x)
echo "x: $x"
echo "$x" | grep -q '^1.0$' || ng "odometry"

# 3. reset service -> x = 0.0
timeout 10 ros2 service call /reset_odom std_srvs/srv/Trigger > /dev/null
x=$(timeout 10 ros2 topic echo --once /odom nav_msgs/msg/Odometry --field pose.pose.position.x)
echo "x after reset: $x"
echo "$x" | grep -q '^0.0$' || ng "reset_odom"

# 4. node survives invalid input
timeout 10 ros2 topic pub -t 2 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: .nan}}" > /dev/null
timeout 10 ros2 topic pub -t 2 /joint_states $JS "{name: [other], position: [1.0]}" > /dev/null
kill -0 $NODE_PID 2> /dev/null || ng "node died on invalid input"

kill -INT $NODE_PID 2> /dev/null
[ "$res" = 0 ] && echo "OK"
exit $res
