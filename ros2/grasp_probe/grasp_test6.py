#!/usr/bin/env python3
"""把持テスト6: IK seed を現在関節角に修正したうえで、高さを掃引"""
import math
import sys

import rclpy

sys.path.insert(0, '/home/ubuntu/cooking')
from grasp_diag2 import Diag2
from cooking_robot import GRIPPER_JOINT, HOME_Q, world_poses, BASE_Z

OPEN_D = -30 * math.pi / 180
CLOSE_D = 10 * math.pi / 180
DX = 0.0145


def main():
    rclpy.init()
    node = Diag2()
    node.pump(0.5)
    node.move_q(HOME_Q, 'home')
    node.pump(0.5)
    node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_D], 1.0)
    node.pump(0.8)
    print('start hand=', round(node.hand, 3), 'q4=', None if node.q4 is None else [round(v, 2) for v in node.q4])

    for z in [0.130, 0.135, 0.140, 0.145, 0.150]:
        p = world_poses().get('carrot')
        x, y = p[0], p[1]
        print(f'=== try z={z:.3f} carrot=({x:.3f},{y:.3f}) hand={node.hand:.3f}')

        # 上へ
        ok_above = False
        for za in (0.175, 0.170, 0.165):
            q = node.ik_down(x + DX, y, za)
            if q is not None:
                node.move_q(q, f'above z={za}', 1.5); node.pump(0.2); ok_above = True
                break
        if not ok_above:
            print('  IK NG above (all)'); continue

        # 開く
        node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_D], 1.0); node.pump(0.5)

        q = node.ik_down(x + DX, y, z)
        if q is None:
            print('  IK NG down z=', z); continue
        node.move_q(q, f'down z={z}', 1.5); node.pump(0.25)

        for i in range(1, 7):
            t = OPEN_D + (CLOSE_D - OPEN_D) * i / 6
            node.send(node.grip_cli, GRIPPER_JOINT, [t], 0.4); node.pump(0.2)
        print(f'  hand after close = {node.hand:.3f}')

        ok = False
        for zl in (z + 0.02, z + 0.03, 0.175):
            qq = node.ik_down(x + DX, y, zl)
            if qq is None:
                continue
            node.move_q(qq, f'lift{zl:.3f}', 1.3); node.pump(0.4)
            p2 = world_poses().get('carrot')
            print(f'   lift {zl:.3f}: carrot base_z={p2[2] - BASE_Z:+.3f} hand={node.hand:.3f}')
            if p2[2] - BASE_Z > 0.06:
                ok = True
        if ok:
            print('SUCCESS z=', z)
            break
        node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_D], 1.0); node.pump(0.4)
        q = node.ik_down(x + DX, y, 0.175)
        if q is not None:
            node.move_q(q, 'up', 1.2)
        node.pump(0.3)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
