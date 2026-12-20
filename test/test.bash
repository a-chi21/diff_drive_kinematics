#!/bin/bash
# SPDX-FileCopyrightText: 2026 Kaifuchi Mao
# SPDX-License-Identifier: BSD-3-Clause

res=0
ng () {
    echo "NG at line $1: $2"
    res=1
}

# near VALUE EXPECTED [TOLERANCE]: succeed if |VALUE - EXPECTED| <= TOLERANCE
near () {
    awk -v a="$1" -v b="$2" -v t="${3:-1e-6}" \
        'BEGIN { if (a == "") exit 1; d = a - b; exit !(d <= t && d >= -t) }'
}

# print "left right" of wheel_cmd while spinning at 1.0 rad/s
wheels () {
    timeout 10 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
        "{angular: {z: 1.0}}" > /dev/null &
    local pid=$!
    timeout 10 ros2 topic echo --once /wheel_cmd std_msgs/msg/Float64MultiArray \
        | sed -n '/^data:/,$p' | awk '/^- / { printf "%s ", $2 }'
    kill $pid 2> /dev/null
}

# print one field of odom
odom () {
    timeout 10 ros2 topic echo --once /odom nav_msgs/msg/Odometry --field "$1" | head -n 1
}

JS='sensor_msgs/msg/JointState'
NAMES='name: [left_wheel_joint, right_wheel_joint]'
NODE=/diff_drive_kinematics

# 0. invalid parameter at startup -> error and exit status 1
out=$(timeout 10 ros2 run diff_drive_kinematics diff_drive_kinematics \
    --ros-args -p wheel_radius:=-1.0 2>&1)
status=$?
[ "$status" = 1 ] || ng "$LINENO" "exit status at invalid startup: $status"
echo "$out" | grep -q 'must be positive' || ng "$LINENO" "error message at invalid startup"

ros2 run diff_drive_kinematics diff_drive_kinematics --ros-args \
    -p wheel_radius:=0.1 -p wheel_separation:=0.4 &
NODE_PID=$!
sleep 5

# 1. spin in place -> left -2.0, right 2.0 [rad/s]
read l r <<< "$(wheels)"
echo "wheel_cmd: $l $r"
near "$l" -2.0 || ng "$LINENO" "left=$l"
near "$r" 2.0 || ng "$LINENO" "right=$r"

# 2. rotate both wheels 10 rad -> x = 1.0 m, y = 0.0 m (radius 0.1 m)
timeout 10 ros2 topic pub -t 3 /joint_states $JS "{$NAMES, position: [0.0, 0.0]}" > /dev/null
timeout 10 ros2 topic pub -t 3 /joint_states $JS "{$NAMES, position: [10.0, 10.0]}" > /dev/null
x=$(odom pose.pose.position.x)
y=$(odom pose.pose.position.y)
echo "x: $x, y: $y"
near "$x" 1.0 || ng "$LINENO" "x=$x"
near "$y" 0.0 || ng "$LINENO" "y=$y"

# 3. no joint_states for 0.5 s -> velocity becomes 0
sleep 1
v=$(odom twist.twist.linear.x)
near "$v" 0.0 || ng "$LINENO" "velocity after timeout=$v"

# 4. reset service -> x = 0.0
timeout 10 ros2 service call /reset_odom std_srvs/srv/Trigger > /dev/null
x=$(odom pose.pose.position.x)
echo "x after reset: $x"
near "$x" 0.0 || ng "$LINENO" "x after reset=$x"

# 5. left -pi, right +pi [rad] -> turn 90 deg in place
#    (turn = 0.1 * 2pi / 0.4 = pi/2, orientation.z = sin(pi/4))
timeout 10 ros2 topic pub -t 3 /joint_states $JS \
    "{$NAMES, position: [6.85840735, 13.14159265]}" > /dev/null
qz=$(odom pose.pose.orientation.z)
x=$(odom pose.pose.position.x)
echo "orientation.z: $qz"
near "$qz" 0.70711 1e-4 || ng "$LINENO" "orientation.z=$qz"
near "$x" 0.0 1e-6 || ng "$LINENO" "x moved while spinning=$x"

# 6. change wheel_radius at runtime -> left -1.0, right 1.0
timeout 10 ros2 param set $NODE wheel_radius 0.2 | grep -q successful \
    || ng "$LINENO" "param set"
read l r <<< "$(wheels)"
echo "wheel_cmd after param set: $l $r"
near "$l" -1.0 || ng "$LINENO" "left=$l"
near "$r" 1.0 || ng "$LINENO" "right=$r"

# 7. invalid values are rejected and the old value is kept
timeout 10 ros2 param set $NODE wheel_radius -1.0 2>&1 | grep -q failed \
    || ng "$LINENO" "accepted negative radius"
timeout 10 ros2 param set $NODE wheel_radius abc 2>&1 | grep -q failed \
    || ng "$LINENO" "accepted string radius"
timeout 10 ros2 param get $NODE wheel_radius | grep -q '0.2' \
    || ng "$LINENO" "param not kept after rejection"

# 8. max_wheel_speed 0.5 -> scaled to left -0.5, right 0.5 (ratio kept)
timeout 10 ros2 param set $NODE max_wheel_speed 0.5 | grep -q successful \
    || ng "$LINENO" "set max_wheel_speed"
read l r <<< "$(wheels)"
echo "wheel_cmd with limit: $l $r"
near "$l" -0.5 || ng "$LINENO" "left=$l"
near "$r" 0.5 || ng "$LINENO" "right=$r"

# 9. node survives invalid input
timeout 10 ros2 topic pub -t 2 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: .nan}}" > /dev/null
timeout 10 ros2 topic pub -t 2 /joint_states $JS "{name: [other], position: [1.0]}" > /dev/null
kill -0 $NODE_PID 2> /dev/null || ng "$LINENO" "node died on invalid input"

# 10. publish_tf -> TF from odom to base_link is published
timeout 10 ros2 param set $NODE publish_tf true | grep -q successful \
    || ng "$LINENO" "set publish_tf"
out=$(timeout 10 ros2 topic echo --once /tf tf2_msgs/msg/TFMessage)
echo "$out" | grep -q 'frame_id: odom' || ng "$LINENO" "tf frame_id"
echo "$out" | grep -q 'child_frame_id: base_link' || ng "$LINENO" "tf child_frame_id"

kill $NODE_PID 2> /dev/null
pkill -f "lib/diff_drive_kinematics/diff_drive_kinematics"
sleep 1

# 11. closed loop with wheel_sim: 0.2 m/s for about 2 s -> moves forward along x
ros2 run diff_drive_kinematics diff_drive_kinematics --ros-args \
    -p wheel_radius:=0.1 -p wheel_separation:=0.4 &
ros2 run diff_drive_kinematics wheel_sim &
sleep 5
timeout 3 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.2}}" > /dev/null
sleep 1
x=$(odom pose.pose.position.x)
y=$(odom pose.pose.position.y)
v=$(odom twist.twist.linear.x)
echo "closed loop x: $x, y: $y, v: $v"
near "$x" 0.35 0.3 || ng "$LINENO" "x with wheel_sim=$x"
near "$y" 0.0 || ng "$LINENO" "y with wheel_sim=$y"
near "$v" 0.0 || ng "$LINENO" "wheel_sim did not stop: v=$v"

pkill -f "lib/diff_drive_kinematics/diff_drive_kinematics"
pkill -f "lib/diff_drive_kinematics/wheel_sim"

sleep 1

# 12. launch file starts both nodes with TF (without RViz)
ros2 launch diff_drive_kinematics sim.launch.py > /dev/null 2>&1 &
LAUNCH_PID=$!
sleep 8
out=$(timeout 10 ros2 topic echo --once /tf tf2_msgs/msg/TFMessage)
echo "$out" | grep -q 'child_frame_id: base_link' || ng "$LINENO" "tf from launch"
timeout 3 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.2}}" > /dev/null
x=$(odom pose.pose.position.x)
echo "launch x: $x"
near "$x" 0.35 0.3 || ng "$LINENO" "x with launch=$x"
kill -INT $LAUNCH_PID 2> /dev/null
sleep 2
pkill -f "lib/diff_drive_kinematics"

[ "$res" = 0 ] && echo "OK"
exit $res
