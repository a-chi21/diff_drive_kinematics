#!/bin/bash
# SPDX-FileCopyrightText: 2026 Kaifuchi Mao
# SPDX-License-Identifier: BSD-3-Clause

res=0
ng () {
    echo "NG: $1"
    res=1
}

wheel_cmd () {
    timeout 10 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
        "{angular: {z: 1.0}}" > /dev/null &
    local pid=$!
    timeout 10 ros2 topic echo --once /wheel_cmd std_msgs/msg/Float64MultiArray
    kill $pid 2> /dev/null
}

ros2 run diff_drive_kinematics diff_drive_kinematics --ros-args \
    -p wheel_radius:=0.1 -p wheel_separation:=0.4 &
NODE_PID=$!
sleep 5

# 1. spin in place -> left -2.0, right 2.0 [rad/s]
out=$(wheel_cmd)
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

# 4. change wheel_radius at runtime -> left -1.0, right 1.0
timeout 10 ros2 param set /diff_drive_kinematics wheel_radius 0.2 | grep -q successful \
    || ng "param set"
out=$(wheel_cmd)
echo "$out"
echo "$out" | grep -q -- '- -1.0' || ng "wheel_cmd left after param set"
echo "$out" | grep -q -- '^- 1.0' || ng "wheel_cmd right after param set"

# 5. invalid value is rejected and the old value is kept
timeout 10 ros2 param set /diff_drive_kinematics wheel_radius -1.0 2>&1 | grep -q failed \
    || ng "reject invalid param"
timeout 10 ros2 param get /diff_drive_kinematics wheel_radius | grep -q '0.2' \
    || ng "param kept after rejection"

# 6. node survives invalid input
timeout 10 ros2 topic pub -t 2 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: .nan}}" > /dev/null
timeout 10 ros2 topic pub -t 2 /joint_states $JS "{name: [other], position: [1.0]}" > /dev/null
kill -0 $NODE_PID 2> /dev/null || ng "node died on invalid input"

kill $NODE_PID 2> /dev/null
pkill -f "lib/diff_drive_kinematics/diff_drive_kinematics"
[ "$res" = 0 ] && echo "OK"
exit $res
