#!/usr/bin/env python3
"""把持テスト7: 元の向き（X下向き=指は水平に前方へ）で、9cm オフセットを補正して掴む

旧姿勢では指は link4 から -Y 方向に 4.5〜13.8cm の位置にあった。
→ link4 を (carrot_x+0.0145, carrot_y+0.09, z) に置けば、指の中央がにんじんに来る。
"""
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
DX, DY = 0.0145, 0.090


class T(Diag2):
    def ik_old(self, x, y, z):
        yaw = math.atan2(y, x) + math.pi
        q = quaternion_from_euler(math.pi, math.pi / 2, yaw)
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


def main():
    rclpy.init()
    node = T()
    node.pump(0.5)
    node.move_q(HOME_Q, 'home')
    node.pump(0.4)
    node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_D], 1.0); node.pump(0.6)
    print('start hand', round(node.hand, 3))

    for z in [0.035, 0.045, 0.030, 0.050]:
        p = world_poses().get('carrot')
        cx, cy = p[0], p[1]
        tx, ty = cx + DX, cy + DY
        print(f'=== try z={z:.3f} carrot=({cx:.3f},{cy:.3f}) -> target ({tx:.3f},{ty:.3f})')
        qa = node.ik_old(tx, ty, 0.12)
        if qa is None:
            print('  IK NG above 0.12'); continue
        node.move_q(qa, 'above', 1.6); node.pump(0.2)
        node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_D], 1.0); node.pump(0.4)
        q = node.ik_old(tx, ty, z)
        if q is None:
            print('  IK NG down'); continue
        node.move_q(q, f'down z={z}', 1.6); node.pump(0.25)
        for i in range(1, 7):
            t = OPEN_D + (CLOSE_D - OPEN_D) * i / 6
            node.send(node.grip_cli, GRIPPER_JOINT, [t], 0.4); node.pump(0.2)
        print(f'  hand after close = {node.hand:.3f}')
        ok = False
        for zl in (z + 0.02, z + 0.04, 0.12):
            qq = node.ik_old(tx, ty, zl)
            if qq is None:
                continue
            node.move_q(qq, f'lift{zl:.3f}', 1.4); node.pump(0.4)
            p2 = world_poses().get('carrot')
            print(f'   lift {zl:.3f}: carrot base_z={p2[2] - BASE_Z:+.3f} hand={node.hand:.3f}')
            if p2[2] - BASE_Z > 0.06:
                ok = True
        if ok:
            print('SUCCESS z=', z); break
        node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_D], 1.0); node.pump(0.4)
        qa = node.ik_old(tx, ty, 0.12)
        if qa is not None:
            node.move_q(qa, 'up', 1.2)
        node.pump(0.2)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
