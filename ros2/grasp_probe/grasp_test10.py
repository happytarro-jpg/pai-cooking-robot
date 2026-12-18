#!/usr/bin/env python3
"""把持テスト10: トマト（円柱）・ブロッコリー（円柱）でも試す"""
import math
import sys

import rclpy

sys.path.insert(0, '/home/ubuntu/cooking')
from grasp_test9 import T
from cooking_robot import (GRIPPER_JOINT, HOME_Q, world_poses, BASE_Z,
                            GRIPPER_OPEN, GRIPPER_CLOSE)

OPEN_FULL = GRIPPER_OPEN
CLOSE_FULL = GRIPPER_CLOSE


def main():
    rclpy.init()
    node = T()
    node.pump(0.5)
    node.move_q(HOME_Q, 'home')
    node.pump(0.3)
    node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_FULL], 1.4); node.pump(0.7)

    for name in ('tomato', 'broccoli', 'carrot'):
        for z in (0.150, 0.160, 0.170):
            p = world_poses().get(name)
            cx, cy = p[0], p[1]
            print(f'=== {name} z={z:.3f} at ({cx:.3f},{cy:.3f}) hand={node.hand:.3f}')
            node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_FULL], 1.2); node.pump(0.6)
            q = node.ik_seed(cx, cy, z, HOME_Q)
            if q is None:
                print('  IK NG down'); continue
            node.move_q(q, f'{name} down z={z}', 1.6); node.pump(0.3)
            for i in range(1, 7):
                t = OPEN_FULL + (CLOSE_FULL - OPEN_FULL) * i / 6
                node.send(node.grip_cli, GRIPPER_JOINT, [t], 0.5); node.pump(0.25)
            print(f'  hand after close = {node.hand:.3f}')
            ok = False
            for zl in (z + 0.01, z + 0.02, z + 0.03, 0.175):
                if zl <= z:
                    continue
                qq = node.solve(cx, cy, zl, [node.q4, HOME_Q])
                if qq is None:
                    continue
                node.move_q(qq, f'lift {zl:.3f}', 1.4); node.pump(0.4)
                p2 = world_poses().get(name)
                print(f'   lift {zl:.3f}: {name} base_z={p2[2] - BASE_Z:+.3f} hand={node.hand:.3f}')
                if p2[2] - BASE_Z > 0.06:
                    ok = True
            if ok:
                print('SUCCESS', name, z); return
            node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_FULL], 1.2); node.pump(0.5)
            qa = node.solve(cx, cy, 0.175, [node.q4, HOME_Q])
            if qa is not None:
                node.move_q(qa, 'up', 1.2)
            node.pump(0.2)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
