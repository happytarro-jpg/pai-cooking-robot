#!/usr/bin/env python3
"""いま閉じているグリッパをそのまま持ち上げられるか確認する"""
import sys
import rclpy

sys.path.insert(0, '/home/ubuntu/cooking')
from grasp_diag2 import Diag2
from cooking_robot import HOME_Q, world_poses, BASE_Z

rclpy.init()
node = Diag2()
p = world_poses().get('carrot')
print('before lift carrot', [round(v, 3) for v in p])
x, y = p[0], p[1]
print('hand', round(node.hand, 3))

for z in (0.150, 0.160, 0.170, 0.175):
    q = node.ik_down(x, y, z)
    if q is None:
        print('IK NG z', z); continue
    node.move_q(q, f'lift z={z}', 1.6)
    node.pump(0.4)
    p2 = world_poses().get('carrot')
    print(f'  after lift z={z}: carrot base_z={p2[2]-BASE_Z:+.3f} hand={node.hand:.3f}')
node.destroy_node()
rclpy.shutdown()
