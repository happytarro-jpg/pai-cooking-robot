#!/usr/bin/env python3
"""hand メッシュの外形と、正しい向き（Z が下向き）で IK が解けるかを確認"""
import math
import struct
import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest, RobotState
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from tf_transformations import quaternion_from_euler

JOINTS = ['crane_plus_joint1', 'crane_plus_joint2', 'crane_plus_joint3', 'crane_plus_joint4']
HOME_Q = [0.0, -1.16, -2.01, -0.73]


def bbox():
    p = ('/home/ubuntu/airobot_ws/install/crane_plus_description/share/crane_plus_description/'
         'meshes/collision/Hand_collision_20201013.stl')
    d = open(p, 'rb').read()
    n = struct.unpack('<I', d[80:84])[0]
    th = -1.570795
    c, s = math.cos(th), math.sin(th)
    mn = [1e9] * 3
    mx = [-1e9] * 3
    for i in range(n):
        off = 84 + i * 50 + 12
        x, y, z = struct.unpack('<3f', d[off:off + 12])
        xr = x * c + z * s
        zr = -x * s + z * c
        for k, v in enumerate((xr, y, zr)):
            mn[k] = min(mn[k], v)
            mx[k] = max(mx[k], v)
    print('hand bbox (link_hand frame) min=', [round(v, 4) for v in mn], 'max=', [round(v, 4) for v in mx])
    print('  -> 指先は z(link_hand) 方向に伸びる？ length along z =', round(mx[2] - mn[2], 4))


class IK(Node):
    def __init__(self):
        super().__init__('ik_orient_test')
        self.cli = self.create_client(GetPositionIK, '/compute_ik')
        self.cli.wait_for_service(timeout_sec=5)

    def ask(self, x, y, z, quat):
        req = GetPositionIK.Request()
        ik = PositionIKRequest()
        ik.group_name = 'arm'
        ik.ik_link_name = 'crane_plus_link_endtip'
        ik.robot_state = RobotState()
        ik.robot_state.joint_state = JointState()
        ik.robot_state.joint_state.name = JOINTS
        ik.robot_state.joint_state.position = HOME_Q
        ik.avoid_collisions = False
        ik.timeout.nanosec = 200_000_000
        ps = PoseStamped()
        ps.header.frame_id = 'crane_plus_base'
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, z
        ps.pose.orientation.x, ps.pose.orientation.y = quat[0], quat[1]
        ps.pose.orientation.z, ps.pose.orientation.w = quat[2], quat[3]
        ik.pose_stamped = ps
        req.ik_request = ik
        fut = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        res = fut.result()
        if res is None or res.error_code.val != 1:
            return None
        return [round(v, 3) for v in res.solution.joint_state.position[:4]]


def main():
    bbox()
    rclpy.init()
    n = IK()
    x, y, z = 0.0, -0.075, 0.06
    print('\n=== IK tests (Z下向き候補) ===')
    for label, quat in [
        ('old: euler(pi, pi/2, atan2+pi)', quaternion_from_euler(math.pi, math.pi / 2, math.atan2(y, x) + math.pi)),
        ('Ry(pi): euler(0, pi, 0)', quaternion_from_euler(0, math.pi, 0)),
        ('euler(0, pi, atan2)', quaternion_from_euler(0, math.pi, math.atan2(y, x))),
        ('euler(0, pi, atan2+pi)', quaternion_from_euler(0, math.pi, math.atan2(y, x) + math.pi)),
        ('euler(pi, -pi/2, atan2+pi)', quaternion_from_euler(math.pi, -math.pi / 2, math.atan2(y, x) + math.pi)),
        ('euler(0, -pi/2, atan2+pi)', quaternion_from_euler(0, -math.pi / 2, math.atan2(y, x) + math.pi)),
    ]:
        print(label, '->', n.ask(x, y, z, quat))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
