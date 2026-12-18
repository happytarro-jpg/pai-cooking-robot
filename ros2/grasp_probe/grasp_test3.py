#!/usr/bin/env python3
"""把持テスト3: 下向き姿勢で z=0.175 を掴み、小さく持ち上げて確認"""
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node

sys.path.insert(0, '/home/ubuntu/cooking')
from grasp_diag2 import Diag2
from cooking_robot import GRIPPER_OPEN, GRIPPER_CLOSE, GRIPPER_JOINT, HOME_Q, log, world_poses, BASE_Z

HERE = '/home/ubuntu/cooking'


def reach_scan(node, x, y):
    print('== IK reach scan (down orientation) ==')
    for z in [0.24, 0.235, 0.23, 0.225, 0.22, 0.21, 0.20, 0.19, 0.18, 0.175, 0.17, 0.16]:
        print(f'  z={z:.3f} ->', 'OK' if node.ik_down(x, y, z) else 'no')


def main():
    rclpy.init()
    node = Diag2()
    scene = json.load(open(HERE + '/scene.json'))
    x, y, _ = scene['carrot']['base']
    px, py, _ = scene['pan']['base']

    node.move_q(HOME_Q, 'home')
    node.grip(False, 'open')
    reach_scan(node, x, y)

    def move_to(z, label, sec=1.5):
        return node.move_q(node.ik_down(x, y, z), f'{label} z={z:.3f}', sec)

    # --- approach ---
    z_g = 0.175
    move_to(0.225, 'above')
    node.grip(False, 'open')
    move_to(z_g, 'down')
    node.pump(0.3)
    before = node.hand
    hand = node.close_stepwise(6)
    log(f'hand {before:.3f} -> {hand:.3f}')

    # --- lift (small) ---
    move_to(0.205, 'lift1')
    node.pump(0.4)
    p = world_poses().get('carrot')
    log(f'after lift1 carrot={p} base_z={None if not p else round(p[2]-BASE_Z,3)}')
    move_to(0.225, 'lift2')
    node.pump(0.4)
    p = world_poses().get('carrot')
    log(f'after lift2 carrot={p} base_z={None if not p else round(p[2]-BASE_Z,3)}')

    # --- carry to pan ---
    node.log = log
    q_above_pan = node.ik_down(px, py, 0.22)
    log('pan above IK: ' + ('ok' if q_above_pan else 'NG'))
    if q_above_pan:
        node.move_q(q_above_pan, 'to_pan_above', 2.2)
        node.pump(0.4)
        p = world_poses().get('carrot')
        log(f'after to_pan carrot={p} base_z={None if not p else round(p[2]-BASE_Z,3)}')
        q_in = node.ik_down(px, py, 0.18)
        log('pan in IK: ' + ('ok' if q_in else 'NG'))
        if q_in:
            node.move_q(q_in, 'to_pan_in', 1.6)
            node.grip(False, 'release')
            node.pump(1.2)
            p = world_poses().get('carrot')
            log(f'after release carrot={p} base_z={None if not p else round(p[2]-BASE_Z,3)}')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
