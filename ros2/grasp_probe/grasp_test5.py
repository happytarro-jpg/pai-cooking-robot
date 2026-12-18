#!/usr/bin/env python3
"""把持テスト5: 摩擦を上げたシーンで、把持点の x オフセットと高さを総当たり"""
import math
import sys

import rclpy

sys.path.insert(0, '/home/ubuntu/cooking')
from grasp_diag2 import Diag2
from cooking_robot import GRIPPER_JOINT, HOME_Q, world_poses, BASE_Z

OPEN_D = -30 * math.pi / 180
CLOSE_D = 10 * math.pi / 180


def main():
    rclpy.init()
    node = Diag2()
    node.move_q(HOME_Q, 'home')
    node.pump(0.5)
    node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_D], 1.0)
    node.pump(0.4)

    cands = [(0.0145, 0.140), (0.0145, 0.135), (0.0145, 0.145), (0.0145, 0.130), (0.0, 0.140)]
    for dx, z in cands:
        p = world_poses().get('carrot')
        x, y = p[0], p[1]
        print(f'=== try dx={dx} z={z:.3f} carrot=({x:.3f},{y:.3f}) hand={node.hand:.3f}')
        q = node.ik_down(x + dx, y, 0.175)
        if q is None:
            print('  IK NG above'); continue
        node.move_q(q, 'above', 1.5); node.pump(0.2)
        node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_D], 0.8); node.pump(0.3)
        q = node.ik_down(x + dx, y, z)
        if q is None:
            print('  IK NG down'); continue
        node.move_q(q, f'down z={z:.3f}', 1.5); node.pump(0.25)
        for i in range(1, 7):
            t = OPEN_D + (CLOSE_D - OPEN_D) * i / 6
            node.send(node.grip_cli, GRIPPER_JOINT, [t], 0.4)
            node.pump(0.2)
        print(f'  hand after close = {node.hand:.3f}')
        ok = False
        for zl in (z + 0.02, z + 0.03, 0.175):
            qq = node.ik_down(x + dx, y, zl)
            if qq is None:
                continue
            node.move_q(qq, f'lift{zl:.3f}', 1.3); node.pump(0.4)
            p2 = world_poses().get('carrot')
            bz = p2[2] - BASE_Z
            print(f'   lift {zl:.3f}: carrot base_z={bz:+.3f} hand={node.hand:.3f}')
            if bz > 0.06:
                ok = True
        if ok:
            print('SUCCESS dx,z =', dx, z)
            for zl in (0.170, 0.175):
                qq = node.ik_down(x + dx, y, zl)
                if qq is not None:
                    node.move_q(qq, f'hold{zl}', 1.2)
                    break
            p2 = world_poses().get('carrot')
            print('holding: carrot base_z=', round(p2[2] - BASE_Z, 3))
            break
        node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_D], 0.8); node.pump(0.3)
        q = node.ik_down(x + dx, y, 0.175)
        if q is not None:
            node.move_q(q, 'up', 1.2)
        node.pump(0.3)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
