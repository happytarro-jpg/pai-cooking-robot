#!/usr/bin/env python3
"""把持の診断2: グリッパを「下向き」に向け直して、段階的に閉じ、接触を確認する

旧実装は手先の X 軸を下向きにしており、実際のグリッパの軸 (link4 の Z) は横向きだった。
ここでは euler(0, pi, atan2(y,x)) で Z 軸を下向きにする。
"""
import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest, RobotState
from geometry_msgs.msg import PoseStamped
from tf_transformations import quaternion_from_euler

sys.path.insert(0, '/home/ubuntu/cooking')
from cooking_robot import (CookingRobot, GRIPPER_OPEN, GRIPPER_CLOSE, GRIPPER_JOINT,
                           JOINTS, HOME_Q, log, world_poses, BASE_Z, Z_ABOVE)

HERE = '/home/ubuntu/cooking'


class Diag2(CookingRobot):
    def __init__(self):
        super().__init__()
        self.hand = None
        self.q4 = None
        self.create_subscription(JointState, '/joint_states', self._js, 20)

    def _js(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if 'crane_plus_joint_hand' in pos:
            self.hand = float(pos['crane_plus_joint_hand'])
        if all(n in pos for n in JOINTS):
            self.q4 = [float(pos[n]) for n in JOINTS]

    def pump(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def ik_down(self, x, y, z, yaw=None):
        yaw = math.atan2(y, x) if yaw is None else yaw
        q = quaternion_from_euler(0.0, math.pi, yaw)
        req = GetPositionIK.Request()
        ik = PositionIKRequest()
        ik.group_name = 'arm'
        ik.ik_link_name = 'crane_plus_link_endtip'
        ik.robot_state = RobotState()
        ik.robot_state.joint_state = JointState()
        ik.robot_state.joint_state.name = JOINTS
        ik.robot_state.joint_state.position = list(self.q4) if self.q4 else HOME_Q
        ik.avoid_collisions = False
        ik.timeout.nanosec = 200_000_000
        ps = PoseStamped()
        ps.header.frame_id = 'crane_plus_base'
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, z
        ps.pose.orientation.x, ps.pose.orientation.y = q[0], q[1]
        ps.pose.orientation.z, ps.pose.orientation.w = q[2], q[3]
        ik.pose_stamped = ps
        req.ik_request = ik
        fut = self.ik_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=4.0)
        res = fut.result()
        if res is None or res.error_code.val != 1:
            return None
        return list(res.solution.joint_state.position)[:4]

    def move_down(self, x, y, z, label, sec=1.8):
        return self.move_q(self.ik_down(x, y, z), f'{label} ({x:+.3f},{y:+.3f},{z:+.3f})', sec)

    def close_stepwise(self, n=6):
        for i in range(1, n + 1):
            target = GRIPPER_OPEN + (GRIPPER_CLOSE - GRIPPER_OPEN) * i / n
            self.send(self.grip_cli, GRIPPER_JOINT, [target], 0.4)
            self.pump(0.2)
        return self.hand


def main():
    rclpy.init()
    node = Diag2()
    scene = json.load(open(os.path.join(HERE, 'scene.json')))
    name = 'carrot'
    x, y, _ = scene[name]['base']
    log(f'target {name} ({x:+.3f},{y:+.3f})')

    node.move_q(HOME_Q, 'home')
    node.grip(False, 'init')
    node.pump(0.4)

    for z in [0.175, 0.160, 0.150, 0.143]:
        log(f'--- try z={z:.3f} ---')
        node.move_down(x, y, z + 0.09, 'above', 1.8)
        node.grip(False, 'open')
        node.move_down(x, y, z, 'down', 1.6)
        node.pump(0.3)
        before = node.hand
        hand = node.close_stepwise(6)
        log(f'  hand open={before:.3f} -> after close={hand:.3f}  (full close=0.668)')
        if hand is not None and hand < 0.60:
            log('  => 接触あり！ 持ち上げて確認')
            node.move_down(x, y, z + 0.095, 'lift', 1.8)
            node.pump(0.5)
            p = world_poses().get(name)
            log(f'  after lift: {name}={p}  base_z={None if not p else round(p[2]-BASE_Z,3)}')
            if p and p[2] - BASE_Z > 0.05:
                log('  === 把持成功（持ち上がった） ===')
                break
        node.grip(False, 'open')
        node.move_down(x, y, z + 0.09, 'up', 1.5)

    node.grip(False, 'end')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
