#!/usr/bin/env python3
"""把持の診断: グリッパを段階的に閉じて、指定位置で止まるか（=接触しているか）を見る

 - 閉じ切ってしまう（+0.66 rad 付近まで行く）→ 何も挟んでいない（空振り）
 - 途中で止まる → 接触している（把持できている可能性）
"""
import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

sys.path.insert(0, '/home/ubuntu/cooking')
from cooking_robot import (CookingRobot, GRIPPER_OPEN, GRIPPER_CLOSE, GRIPPER_JOINT,
                           HOME_Q, log, world_poses, BASE_Z, Z_ABOVE)

HERE = '/home/ubuntu/cooking'


class Diag(CookingRobot):
    def __init__(self):
        super().__init__()
        self.hand = None
        self.create_subscription(JointState, '/joint_states', self._js, 20)

    def _js(self, msg):
        if 'crane_plus_joint_hand' in msg.name:
            self.hand = float(msg.position[msg.name.index('crane_plus_joint_hand')])

    def pump(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)


def main():
    rclpy.init()
    node = Diag()
    scene = json.load(open(os.path.join(HERE, 'scene.json')))
    name = 'carrot'
    x, y, _ = scene[name]['base']
    log(f'diag target {name} at ({x:+.3f},{y:+.3f})')

    node.move_q(HOME_Q, 'home')
    node.grip(False, 'init')
    node.pump(0.5)
    log(f'open hand={node.hand}')
    log(f'open pose {name}: {world_poses().get(name)}')

    z_grasp = float(os.environ.get('Z_GRASP', 0.045))
    node.move_xyz(x, y, Z_ABOVE, 'above', 2.2)
    node.move_xyz(x, y, z_grasp, 'down', 1.8)
    node.pump(0.5)
    log(f'after down hand={node.hand}')
    log(f'after down {name}: {world_poses().get(name)}')

    # 段階的に閉じる
    steps = 12
    for i in range(steps + 1):
        target = GRIPPER_OPEN + (GRIPPER_CLOSE - GRIPPER_OPEN) * i / steps
        node.send(node.grip_cli, GRIPPER_JOINT, [target], 0.4)
        node.pump(0.25)
        log(f'step {i:2d} target={target:+.3f} hand={None if node.hand is None else round(node.hand, 3)}')

    hand_after_close = node.hand
    log('=== lift ===')
    node.move_xyz(x, y, Z_ABOVE, 'lift', 2.0)
    node.pump(0.6)
    p = world_poses().get(name)
    log(f'after lift hand={node.hand} {name}={p}')
    if p:
        log(f'{name} base_z after lift = {p[2] - BASE_Z:+.3f}  (table rest = 0.025)')
    log('=== open & end ===')
    node.grip(False, 'end')
    node.pump(0.3)
    log(f'final hand={node.hand}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
