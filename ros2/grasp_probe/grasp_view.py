#!/usr/bin/env python3
"""閉じた瞬間の画面を撮って確認する"""
import json
import math
import subprocess
import sys

import rclpy

sys.path.insert(0, '/home/ubuntu/cooking')
from grasp_diag2 import Diag2
from cooking_robot import GRIPPER_JOINT, HOME_Q, log, world_poses, BASE_Z

HERE = '/home/ubuntu/cooking'
OPEN_D = -30 * math.pi / 180
CLOSE_D = 10 * math.pi / 180


def shot(name):
    subprocess.run(f'export DISPLAY=:0; import -window root /home/ubuntu/cooking/shots/{name}.png', shell=True)


def main():
    rclpy.init()
    node = Diag2()
    scene = json.load(open(HERE + '/scene.json'))
    live = world_poses().get('carrot')
    x, y = live[0], live[1]
    print('carrot live', round(x, 3), round(y, 3))

    node.move_q(HOME_Q, 'home')
    node.send(node.grip_cli, GRIPPER_JOINT, [OPEN_D], 1.0)
    node.pump(0.3)

    z = float(sys.argv[1]) if len(sys.argv) > 1 else 0.140
    q = node.ik_down(x, y, z)
    print('ik', q)
    node.move_q(q, f'down z={z}', 2.0)
    node.pump(0.3)
    print('hand before close', round(node.hand, 3))
    for i in range(1, 7):
        t = OPEN_D + (CLOSE_D - OPEN_D) * i / 6
        node.send(node.grip_cli, GRIPPER_JOINT, [t], 0.4)
        node.pump(0.2)
    print('hand after close', round(node.hand, 3))
    shot('closed')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
