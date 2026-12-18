#!/usr/bin/env python3
"""把持テスト9: 接触が取れた設定（z=0.175, dx=0, full-open→full-close, HOME seed）で、
   持ち上げは毎回 seed を変えて再挑戦する"""
import math
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest, RobotState
from geometry_msgs.msg import PoseStamped
from tf_transformations import quaternion_from_euler

sys.path.insert(0, '/home/ubuntu/cooking')
from grasp_diag2 import Diag2
from cooking_robot import (GRIPPER_JOINT, HOME_Q, JOINTS, world_poses, BASE_Z,
                            GRIPPER_OPEN, GRIPPER_CLOSE)

OPEN_FULL = GRIPPER_OPEN
CLOSE_FULL = GRIPPER_CLOSE


class T(Diag2):
    def ik_seed(self, x, y, z, seed):
        yaw = math.atan2(y, x)
        q = quaternion_from_euler(0.0, math.pi, yaw)
        req = GetPositionIK.Request()
        ik = PositionIKRequest()
        ik.group_name = 'arm'
        ik.ik_link_name = 'crane_plus_link_endtip'
        ik.robot_state = RobotState()
        ik.robot_state.joint_state = JointState()
        ik.robot_state.joint_state.name = JOINTS
        ik.robot_state.joint_state.position = [float(v) for v in seed]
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

    def solve(self, x, y, z, seeds):
        for s in seeds:
            if s is None:
                continue
            q = self.ik_seed(x, y, z, s)
            if q is not None:
                return q
        return None


def main():
    rclpy.init()
    node = T()
    node.pump(0.5)
    node.move_q(HOME_Q, 'home')
    node.pump(0.4)
    node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_FULL], 1.4); node.pump(0.8)
    print('start hand', round(node.hand, 3))

    p = world_poses().get('carrot')
    cx, cy = p[0], p[1]
    print('carrot', round(cx, 3), round(cy, 3))
    z = 0.175

    q = node.ik_seed(cx, cy, z, HOME_Q)
    print('down ik', None if q is None else [round(v, 2) for v in q])
    node.move_q(q, 'down z=0.175', 1.8); node.pump(0.4)

    for i in range(1, 7):
        t = OPEN_FULL + (CLOSE_FULL - OPEN_FULL) * i / 6
        node.send(node.grip_cli, GRIPPER_JOINT, [t], 0.5); node.pump(0.25)
    print(f'hand after close = {node.hand:.3f}')

    for zl in (0.185, 0.195, 0.205, 0.215, 0.225, 0.175):
        qq = node.solve(cx, cy, zl, [node.q4, HOME_Q])
        if qq is None:
            print('  IK NG lift', zl); continue
        node.move_q(qq, f'lift {zl}', 1.5); node.pump(0.4)
        p2 = world_poses().get('carrot')
        print(f'  lift {zl:.3f}: carrot base_z={p2[2] - BASE_Z:+.3f} hand={node.hand:.3f}')
        if p2[2] - BASE_Z > 0.06:
            print('SUCCESS lift z=', zl)
            break

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
