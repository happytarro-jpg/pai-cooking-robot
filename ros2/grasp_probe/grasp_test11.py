#!/usr/bin/env python3
"""把持テスト11: yaw を変えて「指の当たり方」を変える。
   z は 0.155 / 0.165（持ち上げ余地を残す）。yaw = atan2(y,x) + offset。
"""
import math
import sys

import rclpy
import tf_transformations as tf

sys.path.insert(0, '/home/ubuntu/cooking')
from grasp_diag2 import Diag2
from cooking_robot import (GRIPPER_JOINT, HOME_Q, JOINTS, world_poses, BASE_Z,
                            GRIPPER_OPEN, GRIPPER_CLOSE)
import rclpy.node
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest, RobotState
from geometry_msgs.msg import PoseStamped
import math as m

OPEN_FULL = GRIPPER_OPEN
CLOSE_FULL = GRIPPER_CLOSE


class T(Diag2):
    def ik_yaw(self, x, y, z, yaw, seed):
        q = tf.quaternion_from_euler(0.0, math.pi, yaw)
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


def main():
    rclpy.init()
    node = T()
    node.pump(0.5)
    node.move_q(HOME_Q, 'home'); node.pump(0.3)
    node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_FULL], 1.4); node.pump(0.6)

    offs = [0.0, 45.0, -45.0, 90.0, -90.0, 180.0]
    for z in (0.165, 0.155):
        for off in offs:
            p = world_poses().get('carrot')
            cx, cy = p[0], p[1]
            yaw = math.atan2(cy, cx) + math.radians(off)
            print(f'=== off={off:+.0f} z={z:.3f} carrot=({cx:.3f},{cy:.3f}) hand={node.hand:.3f}')
            node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_FULL], 1.2); node.pump(0.5)
            q = node.ik_yaw(cx, cy, z, yaw, HOME_Q)
            if q is None:
                print('  IK NG down'); continue
            node.move_q(q, f'down off={off:+.0f} z={z}', 1.6); node.pump(0.3)
            for i in range(1, 7):
                t = OPEN_FULL + (CLOSE_FULL - OPEN_FULL) * i / 6
                node.send(node.grip_cli, GRIPPER_JOINT, [t], 0.5); node.pump(0.25)
            print(f'  hand after close = {node.hand:.3f}')
            ok = False
            for zl in (z + 0.01, z + 0.02, 0.175):
                if zl <= z:
                    continue
                qq = node.ik_yaw(cx, cy, zl, yaw, node.q4 or HOME_Q)
                if qq is None:
                    qq = node.ik_yaw(cx, cy, zl, yaw, HOME_Q)
                if qq is None:
                    continue
                node.move_q(qq, f'lift {zl:.3f}', 1.4); node.pump(0.4)
                p2 = world_poses().get('carrot')
                print(f'   lift {zl:.3f}: carrot base_z={p2[2] - BASE_Z:+.3f} hand={node.hand:.3f}')
                if p2[2] - BASE_Z > 0.06:
                    ok = True
            if ok:
                print('SUCCESS off=', off, 'z=', z); return
            node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_FULL], 1.2); node.pump(0.4)
            qa = node.ik_yaw(cx, cy, 0.175, yaw, node.q4 or HOME_Q)
            if qa is not None:
                node.move_q(qa, 'up', 1.2)
            else:
                node.move_q(HOME_Q, 'home', 1.4)
            node.pump(0.2)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
