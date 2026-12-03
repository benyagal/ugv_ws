#!/usr/bin/env python3
"""Navigacios meresek a jegyzokonyvhoz (N1 statikus, N4 celra allas), CSV-be.

Pontfajl (CSV, # = megjegyzes): id,x,y,yaw_fok  - a bemert pontok map koordinatai.

N1 - a robotot kezzel a pontra allitod (jelolt referenciapont a pont felett), Enter:
    ros2 run ugv_tools nav_test --ros-args -p mode:=static -p points:=<pontok.csv> -p out:=<N1.csv>
N4 - a robot Nav2-vel megy a pontra, utana a valodi elterest mered:
    ros2 run ugv_tools nav_test --ros-args -p mode:=goals -p points:=<pontok.csv> -p out:=<N4.csv>
Kell: lokalizacio (/odometry/global, /uwb/pose), N4-hez a Nav2 is.
"""
import csv
import math
import os
import time
from collections import Counter
from datetime import datetime

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

FIELDS = ['ido', 'mod', 'pont', 'ismetles', 'ref_x', 'ref_y', 'ref_yaw_fok',
          'ekf_atlag_hiba_cm', 'ekf_max_hiba_cm', 'ekf_szoras_cm', 'ekf_irany_hiba_fok',
          'uwb_atlag_hiba_cm', 'uwb_max_hiba_cm', 'uwb_szoras_cm', 'uwb_elerhetoseg_pct', 'uwb_max_kieses_s',
          'start_x', 'start_y', 'eredmeny', 'menetido_s', 'ut_m', 'helyreallitasok',
          'valodi_dx_cm', 'valodi_dy_cm', 'valodi_dyaw_fok', 'megjegyzes']


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def load_points(path):
    pts = {}
    with open(path) as f:
        for line in f:
            line = line.split('#')[0].strip()
            if not line:
                continue
            p = [v.strip() for v in line.split(',')]
            if p[0].lower() == 'id':
                continue
            pts[p[0]] = (float(p[1]), float(p[2]), float(p[3]) if len(p) > 3 and p[3] else 0.0)
    return pts


class NavTest(Node):
    def __init__(self):
        super().__init__('nav_test')
        self.mode = self.declare_parameter('mode', 'static').value
        self.points = load_points(self.declare_parameter('points', '').value)
        self.out = self.declare_parameter('out', f'nav_test_{self.mode}.csv').value
        self.duration = self.declare_parameter('duration', 30.0).value
        self.settle = self.declare_parameter('settle', 2.0).value
        self.goal_timeout = self.declare_parameter('goal_timeout', 180.0).value
        self.ekf, self.uwb, self.rec = [], [], False
        self.last_ekf = None
        self.create_subscription(Odometry, '/odometry/global', self._on_ekf, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/uwb/pose', self._on_uwb, 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.reps = Counter()

    def _on_ekf(self, m):
        p = m.pose.pose
        self.last_ekf = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.rec:
            self.ekf.append((time.monotonic(),) + self.last_ekf)

    def _on_uwb(self, m):
        if self.rec:
            self.uwb.append((time.monotonic(), m.pose.pose.position.x, m.pose.pose.position.y))

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def record(self, sec):
        self.ekf, self.uwb, self.rec = [], [], True
        t0 = time.monotonic()
        self.spin_for(sec)
        self.rec = False
        return t0, t0 + sec

    def pos_stats(self, samples, ref, t0, t1):
        if not samples:
            return {}
        xs = [s[1] for s in samples]
        ys = [s[2] for s in samples]
        mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
        err = [math.hypot(x - ref[0], y - ref[1]) for x, y in zip(xs, ys)]
        sd = math.sqrt(sum((x - mx) ** 2 + (y - my) ** 2 for x, y in zip(xs, ys)) / len(xs))
        ts = [t0] + [s[0] for s in samples] + [t1]
        bins = {int((s[0] - t0) / 0.5) for s in samples}
        return {'atlag': math.hypot(mx - ref[0], my - ref[1]) * 100, 'max': max(err) * 100, 'szoras': sd * 100,
                'elerhetoseg': 100.0 * len(bins) / max(1, math.ceil((t1 - t0) / 0.5)),
                'max_kieses': max(b - a for a, b in zip(ts, ts[1:])), 'mean': (mx, my)}

    def ask_point(self):
        pid = input('\nPont azonosito (Enter = kilepes): ').strip()
        if not pid:
            return None
        if pid not in self.points:
            print(f'Nincs ilyen pont. Ismert: {", ".join(self.points)}')
            return self.ask_point()
        x, y, yaw = self.points[pid]
        v = input(f'Irany fokban [{yaw:.0f}]: ').strip()
        return pid, x, y, float(v) if v else yaw

    def write(self, row):
        new = not os.path.exists(self.out)
        with open(self.out, 'a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=FIELDS)
            if new:
                w.writeheader()
            w.writerow({k: (f'{v:.2f}' if isinstance(v, float) else v) for k, v in row.items()})
        print(f'Mentve: {self.out}')

    def base_row(self, pid, x, y, yaw):
        key = f'{pid}/{yaw:.0f}'
        self.reps[key] += 1
        return {'ido': datetime.now().isoformat(timespec='seconds'), 'mod': self.mode, 'pont': pid,
                'ismetles': self.reps[key], 'ref_x': x, 'ref_y': y, 'ref_yaw_fok': yaw}

    def run_static(self):
        while (p := self.ask_point()) is not None:
            pid, x, y, yaw = p
            input(f'Robot a {pid} ponton {yaw:.0f} fokkal? Enter = meres indul ({self.duration:.0f} s)')
            t0, t1 = self.record(self.duration)
            e = self.pos_stats(self.ekf, (x, y), t0, t1)
            u = self.pos_stats(self.uwb, (x, y), t0, t1)
            row = self.base_row(pid, x, y, yaw)
            if e:
                s = sum(math.sin(v[3]) for v in self.ekf)
                c = sum(math.cos(v[3]) for v in self.ekf)
                row.update(ekf_atlag_hiba_cm=e['atlag'], ekf_max_hiba_cm=e['max'], ekf_szoras_cm=e['szoras'],
                           ekf_irany_hiba_fok=wrap_deg(math.degrees(math.atan2(s, c)) - yaw))
            if u:
                row.update(uwb_atlag_hiba_cm=u['atlag'], uwb_max_hiba_cm=u['max'], uwb_szoras_cm=u['szoras'],
                           uwb_elerhetoseg_pct=u['elerhetoseg'], uwb_max_kieses_s=u['max_kieses'])
            else:
                row.update(uwb_elerhetoseg_pct=0.0, uwb_max_kieses_s=self.duration)
            self.show(row)
            row['megjegyzes'] = input('Megjegyzes: ').strip()
            self.write(row)

    def run_goals(self):
        if not self.nav.wait_for_server(timeout_sec=10.0):
            raise SystemExit('Nincs navigate_to_pose action szerver (fut a Nav2?)')
        while (p := self.ask_point()) is not None:
            pid, x, y, yaw = p
            input(f'Enter = indulas a {pid} pontra')
            self.spin_for(0.5)
            row = self.base_row(pid, x, y, yaw)
            if self.last_ekf:
                row.update(start_x=self.last_ekf[0], start_y=self.last_ekf[1])
            row.update(self.navigate(x, y, math.radians(yaw)))
            print(f'{row["eredmeny"]}, {row["menetido_s"]:.1f} s; allas {self.settle:.0f} s, majd 3 s meres')
            self.spin_for(self.settle)
            t0, t1 = self.record(3.0)
            e = self.pos_stats(self.ekf, (x, y), t0, t1)
            if e:
                s = sum(math.sin(v[3]) for v in self.ekf)
                c = sum(math.cos(v[3]) for v in self.ekf)
                row.update(ekf_atlag_hiba_cm=e['atlag'], ekf_irany_hiba_fok=wrap_deg(
                    math.degrees(math.atan2(s, c)) - yaw))
            self.show(row)
            v = input('Valodi elteres a celjeltol, map tengelyek: dx_cm dy_cm dyaw_fok (Enter = kihagy): ').split()
            if len(v) == 3:
                row.update(valodi_dx_cm=float(v[0]), valodi_dy_cm=float(v[1]), valodi_dyaw_fok=float(v[2]))
            row['megjegyzes'] = input('Megjegyzes: ').strip()
            self.write(row)

    def navigate(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        fb = {'rec': 0}

        def on_fb(m):
            fb['rec'] = m.feedback.number_of_recoveries

        t0 = time.monotonic()
        self.ekf, self.rec = [], True
        fut = self.nav.send_goal_async(goal, feedback_callback=on_fb)
        rclpy.spin_until_future_complete(self, fut)
        handle = fut.result()
        if not handle.accepted:
            self.rec = False
            return {'eredmeny': 'ELUTASITVA', 'menetido_s': 0.0}
        res = handle.get_result_async()
        try:
            while not res.done() and time.monotonic() - t0 < self.goal_timeout:
                rclpy.spin_once(self, timeout_sec=0.1)
        except KeyboardInterrupt:
            pass
        if not res.done():
            rclpy.spin_until_future_complete(self, handle.cancel_goal_async())
            status = 'MEGSZAKITVA'
        else:
            status = {GoalStatus.STATUS_SUCCEEDED: 'SIKER', GoalStatus.STATUS_ABORTED: 'HIBA',
                      GoalStatus.STATUS_CANCELED: 'MEGSZAKITVA'}.get(res.result().status, 'ISMERETLEN')
        self.rec = False
        path = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(self.ekf, self.ekf[1:]))
        return {'eredmeny': status, 'menetido_s': time.monotonic() - t0, 'ut_m': path,
                'helyreallitasok': fb['rec']}

    @staticmethod
    def show(row):
        print('  ' + ', '.join(f'{k} {v:.1f}' if isinstance(v, float) else f'{k} {v}'
                               for k, v in row.items() if k not in ('ido', 'mod')))


def main():
    # Ctrl+C must not shut down the context: a running Nav2 goal still has to be cancelled
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = NavTest()
    if not node.points:
        raise SystemExit('Nincs pontfajl (-p points:=...)')
    try:
        node.run_goals() if node.mode == 'goals' else node.run_static()
    except (KeyboardInterrupt, EOFError):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
