#!/usr/bin/env python3
"""把持テスト4: crane_plus 公式 endtip デモと同じ設定で掴む

公式 (endtip_demo.launch.py): endtip は link4 から z+0.09 / rpy(0,-1.57,0)。
→ link4 を「Z下向き」にし、link4 z = endtip z + 0.09。
公式のグリッパ角度: open -30deg = -0.524, close +10deg = +0.175。
"""
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node

sys.path.insert(0, '/home/ubuntu/cooking')
from grasp_diag2 import Diag2
from cooking_robot import GRIPPER_JOINT, HOME_Q, log, world_poses, BASE_Z

HERE = '/home/ubuntu/cooking'
OPEN_D = -30 * math.pi / 180     # 公式の open
CLOSE_D = 10 * math.pi / 180     # 公式の close


def main():
    rclpy.init()
    node = Diag2()
    scene = json.load(open(HERE + '/scene.json'))
    live = world_poses().get('carrot') or [scene['carrot']['base'][0], scene['carrot']['base'][1], 1.04]
    x, y = live[0], live[1]
    px, py, _ = scene['pan']['base']
    print('carrot', x, y, 'pan', px, py)

    node.move_q(HOME_Q, 'home')
    node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_D], 1.0)
    node.pump(0.3)
    print('gripper open ->', round(node.hand, 3))

    def ik_go(tx, ty, tz, label, sec=1.8):
        q = node.ik_down(tx, ty, tz)
        if q is None:
            print(f'  IK NG {label} ({tx:+.3f},{ty:+.3f},{tz:.3f})')
            return False
        node.move_q(q, f'{label} ({tx:+.3f},{ty:+.3f},{tz:.3f})', sec)
        node.pump(0.25)
        return True

    # 上から近づく（reach できる 0.175）→ 0.14 へ降下
    ik_go(x, y, 0.175, 'above')
    ik_go(x, y, 0.140, 'down')
    node.pump(0.2)
    print('hand before close', round(node.hand, 3))

    # 公式どおり close へ（段階的に）
    for i in range(1, 7):
        t = OPEN_D + (CLOSE_D - OPEN_D) * i / 6
        node.send(node.grip_cli, GRIPPER_JOINT, [t], 0.4)
        node.pump(0.2)
    print('hand after close', round(node.hand, 3))

    # リフト（IK が通る範囲で）
    lifted = False
    for z in (0.150, 0.160, 0.170):
        if ik_go(x, y, z, f'lift{z:.3f}'):
            p = world_poses().get('carrot')
            bz = None if not p else round(p[2] - BASE_Z, 3)
            print(f'  carrot base_z={bz} hand={node.hand:.3f}')
            if bz is not None and bz > 0.05:
                lifted = True
    if not lifted:
        print('!! 持ち上がらなかった')
    else:
        print('=== 持ち上がった！ ===')
        for z in (0.165, 0.175):
            if ik_go(px, py, z, f'to_pan{z:.3f}', 2.2):
                p = world_poses().get('carrot')
                print('  after to_pan carrot base_z=', None if not p else round(p[2] - BASE_Z, 3))
                break
        ik_go(px, py, 0.150, 'pan_drop')
        node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_D], 1.0)
        node.pump(1.2)
        p = world_poses().get('carrot')
        print('  after release carrot=', None if not p else [round(v, 3) for v in p], 'base_z=', None if not p else round(p[2] - BASE_Z, 3))

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
