#!/usr/bin/env python3
"""Robot kezzel a predock pozban (toltotol 1,0 m-re, a tolto fele nez), UWB lokalizacio fut:
    ros2 run ugv_tools dock_measure
10 s map -> base_footprint atlag; kiirja a mission.yaml / uwb_teb.yaml ertekeket
es egy ellenorzo navigate_to_pose parancsot.
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

DURATION = 10.0
DOCK_OFFSET = 0.875  # predock -> dock centre along yaw (see uwb_teb.yaml dock_layer)


def main():
    rclpy.init()
    node = Node('dock_measure')
    buf = Buffer()
    TransformListener(buf, node)
    xs, ys, s, c = [], [], 0.0, 0.0
    print(f'Meres {DURATION:.0f} s - ne mozgasd a robotot...')
    end = time.monotonic() + DURATION
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            t = buf.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            continue
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        xs.append(t.transform.translation.x)
        ys.append(t.transform.translation.y)
        s += math.sin(yaw)
        c += math.cos(yaw)
    node.destroy_node()
    rclpy.shutdown()
    if not xs:
        raise SystemExit('Nincs map -> base_footprint transzformacio (fut a lokalizacio?)')

    x, y, yaw = sum(xs) / len(xs), sum(ys) / len(ys), math.atan2(s, c)
    spread = max(max(xs) - min(xs), max(ys) - min(ys))
    deg = math.degrees(yaw)
    dx, dy = x + DOCK_OFFSET * math.cos(yaw), y + DOCK_OFFSET * math.sin(yaw)
    print(f'\n{len(xs)} minta, pozicio szoras {spread * 100:.0f} cm\n')
    print('ugv_mission/param/mission.yaml:')
    print(f'  predock_pose: [{x:.3f}, {y:.3f}, {deg:.1f}]\n')
    print('ugv_nav/param/uwb_teb.yaml (local_costmap ES global_costmap dock_layer):')
    print(f'  pose: [{dx:.3f}, {dy:.3f}, {deg:.1f}]\n')
    print('Ellenorzes (robotot elvinni, majd ezzel visszakuldeni a predock pozba):')
    print('ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose '
          f'"{{pose: {{header: {{frame_id: map}}, pose: {{position: {{x: {x:.3f}, y: {y:.3f}}}, '
          f'orientation: {{z: {math.sin(yaw / 2):.4f}, w: {math.cos(yaw / 2):.4f}}}}}}}}}"')


if __name__ == '__main__':
    main()
