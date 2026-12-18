#!/usr/bin/env python3
"""把持テスト8: 降下は HOME_Q seed の枝（接触した枝）、持ち上げは現在 q seed も試す"""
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
from cooking_robot import GRIPPER_JOINT, HOME_Q, JOINTS, world_poses, BASE_Z

OPEN_D = -30 * math.pi / 180
CLOSE_D = 10 * math.pi / 180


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
    node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_D], 1.0); node.pump(0.6)
    print('start hand', round(node.hand, 3), 'q4', None if node.q4 is None else [round(v, 3) for v in node.q4])

    attempts = [
        (0.0, 0.175), (0.0145, 0.140), (0.0, 0.160), (0.0145, 0.150),
        (0.0145, 0.175), (0.0, 0.150),
    ]
    for dx, z in attempts:
        p = world_poses().get('carrot')
        cx, cy = p[0], p[1]
        tx = cx + dx
        print(f'=== try dx={dx} z={z:.3f} carrot=({cx:.3f},{cy:.3f}) hand={node.hand:.3f}')

        # 上へ（現在 q の枝も可）
        qa = node.solve(tx, cy, 0.175, [node.q4, HOME_Q])
        if qa is None:
            print('  IK NG above'); continue
        node.move_q(qa, 'above', 1.5); node.pump(0.2)
        node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_D], 1.0); node.pump(0.5)

        # 降下は HOME_Q seed の枝を優先（接触した枝）
        q = node.solve(tx, cy, z, [HOME_Q, node.q4])
        if q is None:
            print('  IK NG down'); continue
        node.move_q(q, f'down z={z}', 1.5); node.pump(0.25)

        for i in range(1, 7):
            t = OPEN_D + (CLOSE_D - OPEN_D) * i / 6
            node.send(node.grip_cli, GRIPPER_JOINT, [t], 0.4); node.pump(0.2)
        print(f'  hand after close = {node.hand:.3f}')

        ok = False
        for zl in (z + 0.015, z + 0.03, 0.19, 0.20):
            qq = node.solve(tx, cy, zl, [node.q4, HOME_Q])
            if qq is None:
                continue
            node.move_q(qq, f'lift{zl:.3f}', 1.4); node.pump(0.4)
            p2 = world_poses().get('carrot')
            print(f'   lift {zl:.3f}: carrot base_z={p2[2] - BASE_Z:+.3f} hand={node.hand:.3f}')
            if p2[2] - BASE_Z > 0.06:
                ok = True
        if ok:
            print('SUCCESS dx,z =', dx, z)
            break
        node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_D], 1.0); node.pump(0.4)
        qa = node.solve(tx, cy, 0.175, [node.q4, HOME_Q])
        if qa is not None:
            node.move_q(qa, 'up', 1.2)
        node.pump(0.3)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
