#!/bin/bash
# 環境リセット→起動→シーン生成（録画なし）
source /opt/ros/humble/setup.bash
source /home/ubuntu/airobot_ws/install/setup.bash
export DISPLAY=:0
cd /home/ubuntu/cooking

pkill -9 -f cooking_robot.py 2>/dev/null
pkill -9 -f grasp_diag.py 2>/dev/null
pkill -9 -f "ros2 launch crane_plus" 2>/dev/null
pkill -9 -f "ign gazebo" 2>/dev/null
pkill -9 -f move_group 2>/dev/null
pkill -9 -f rviz2 2>/dev/null
sleep 4
rm -rf /tmp/ign* 2>/dev/null

cd /home/ubuntu
nohup ros2 launch crane_plus_gazebo crane_plus_with_table.launch.py > /tmp/crane_launch.log 2>&1 &
for i in $(seq 1 60); do
  if timeout 3 ros2 topic echo /joint_states --once > /dev/null 2>&1; then
    echo "joint_states ready (${i})"
    break
  fi
  sleep 2
done
sleep 4
pkill -f rviz2 2>/dev/null
sleep 3

cd /home/ubuntu/cooking
timeout 120 python3 -u build_scene.py 2>&1 | tail -6
timeout 30 python3 set_camera.py 0.40 -0.58 1.30 0.0 -0.10 1.02 2>&1 | tail -1
echo "bringup done"
