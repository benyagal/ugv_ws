#!/usr/bin/env python3
"""Navigacios bag kiertekeles (N1-N4 tesztek, foleg N2 / N3):
    ros2 run ugv_tools nav_bag_eval <bag> [--from S] [--to S] [--path "x,y;x,y;..."]
Kell: /uwb/pose, /odometry/global, /odometry/local. Opcionalis: /plan, /behavior_tree_log.
Az EKF-UWB elteres NEM valodi hiba (nincs referencia), csak konzisztencia / zaj.
"""
import argparse
import math

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TOPICS = {
    '/uwb/pose': 'geometry_msgs/msg/PoseWithCovarianceStamped',
    '/odometry/global': 'nav_msgs/msg/Odometry',
    '/odometry/local': 'nav_msgs/msg/Odometry',
    '/plan': 'nav_msgs/msg/Path',
    '/behavior_tree_log': 'nav2_msgs/msg/BehaviorTreeLog',
}
RECOVERY_THR = 0.15  # m, EKF-UWB elteres a kieses utani "helyreallt" allapothoz


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read_bag(uri):
    reader = rosbag2_py.SequentialReader()
    storage = 'mcap' if uri.endswith('.mcap') else 'sqlite3'
    reader.open(rosbag2_py.StorageOptions(uri=uri, storage_id=storage),
                rosbag2_py.ConverterOptions('', ''))
    have = {t.name for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in TOPICS if t in have]))
    types = {t: get_message(ty) for t, ty in TOPICS.items()}
    meta = reader.get_metadata()
    d = {'uwb': [], 'glob': [], 'loc': [], 'plan': [], 'bt': [],
         't_first': meta.starting_time.nanoseconds * 1e-9}
    d['t_last'] = d['t_first'] + meta.duration.nanoseconds * 1e-9
    while reader.has_next():
        topic, raw, t = reader.read_next()
        t *= 1e-9
        m = deserialize_message(raw, types[topic])
        if topic == '/uwb/pose':
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            d['uwb'].append((t, st, m.pose.pose.position.x, m.pose.pose.position.y))
        elif topic == '/odometry/global':
            p = m.pose.pose
            d['glob'].append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
        elif topic == '/odometry/local':
            p = m.pose.pose
            d['loc'].append((t, p.position.x, p.position.y, yaw_of(p.orientation),
                             m.twist.twist.linear.x, m.twist.twist.angular.z))
        elif topic == '/plan' and m.poses:
            pts = np.array([(ps.pose.position.x, ps.pose.position.y) for ps in m.poses])
            d['plan'].append((t, pts, yaw_of(m.poses[-1].pose.orientation)))
        elif topic == '/behavior_tree_log':
            for e in m.event_log:
                d['bt'].append((t, e.node_name, e.previous_status, e.current_status))
    for k in ('uwb', 'glob', 'loc'):
        d[k] = np.array(d[k]) if d[k] else np.zeros((0, 6))
    return d


def interp(ts, t, vals, angle=False):
    v = np.unwrap(vals) if angle else vals
    return np.interp(ts, t, v)


def stats(a, scale=100.0):
    a = np.asarray(a) * scale
    if a.size == 0:
        return 'n/a'
    return (f'atlag {a.mean():.1f}, median {np.median(a):.1f}, p95 {np.percentile(a, 95):.1f}, '
            f'max {a.max():.1f} (n={a.size})')


def runs(mask):
    """[i0, i1) indexek, ahol mask folyamatosan igaz."""
    out, start = [], None
    for i, m in enumerate(mask):
        if m and start is None:
            start = i
        elif not m and start is not None:
            out.append((start, i))
            start = None
    if start is not None:
        out.append((start, len(mask)))
    return out


def polyline_dist(p, pts):
    if len(pts) == 1:
        return float(np.hypot(*(p - pts[0])))
    a, b = pts[:-1], pts[1:]
    ab = b - a
    l2 = np.maximum((ab ** 2).sum(1), 1e-12)
    s = np.clip(((p - a) * ab).sum(1) / l2, 0.0, 1.0)
    proj = a + ab * s[:, None]
    return float(np.min(np.hypot(*(p - proj).T)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--from', dest='t_from', type=float, default=0.0, help='kezdet (s, bag elejetol)')
    ap.add_argument('--to', dest='t_to', type=float, default=1e9, help='vege (s, bag elejetol)')
    ap.add_argument('--gap', type=float, default=1.0, help='UWB kieses kuszob (s)')
    ap.add_argument('--jump', type=float, default=0.15, help='UWB ugras kuszob az odometriahoz kepest (m)')
    ap.add_argument('--path', default='', help='referencia palya: "x,y;x,y;..." (map, m)')
    a = ap.parse_args()

    d = read_bag(a.bag)
    t0 = d['t_first']
    lo, hi = t0 + a.t_from, t0 + min(a.t_to, d['t_last'] - t0)

    def cut(arr):
        return arr[(arr[:, 0] >= lo) & (arr[:, 0] <= hi)] if len(arr) else arr

    uwb, glob, loc = cut(d['uwb']), cut(d['glob']), cut(d['loc'])
    span = hi - lo
    print(f'Bag: {a.bag}\nIdoablak: {lo - t0:.1f} - {hi - t0:.1f} s ({span:.1f} s)')
    print(f'Mintak: UWB {len(uwb)}, EKF global {len(glob)}, EKF local {len(loc)}')
    if len(uwb) < 10 or len(glob) < 10 or len(loc) < 10:
        raise SystemExit('Keves adat (/uwb/pose, /odometry/global, /odometry/local kell).')
    rel = lambda t: t - t0  # noqa: E731

    # --- 1. UWB rendelkezesre allas, kiesesek, helyreallas (N1 / N3) ---
    ut = uwb[:, 0]
    dts = np.diff(np.concatenate(([lo], ut, [hi])))
    nominal = float(np.median(np.diff(ut)))
    gap_idx = np.where(dts > a.gap)[0]
    lost = float(dts[gap_idx].sum())
    res = np.hypot(uwb[:, 2] - interp(ut, glob[:, 0], glob[:, 1]),
                   uwb[:, 3] - interp(ut, glob[:, 0], glob[:, 2]))
    print(f'\n[1] UWB: {1 / nominal:.1f} Hz nevleges, rendelkezesre allas {100 * (1 - lost / span):.1f} % '
          f'(kieses > {a.gap:.1f} s: {len(gap_idx)} db, osszesen {lost:.1f} s)')
    for g in gap_idx:
        start = lo if g == 0 else ut[g - 1]
        if g >= len(ut):
            print(f'    {rel(start):7.1f} s  {dts[g]:5.1f} s kieses  (a bag vegeig nem jott vissza)')
            continue
        pos = uwb[g - 1, 2:4] if g > 0 else uwb[g, 2:4]
        jump = res[g]
        ok = np.where(res[g:] < RECOVERY_THR)[0]
        rec = 'nem allt helyre'
        for k in ok:
            if k + 3 <= len(res) - g and np.all(res[g + k:g + k + 3] < RECOVERY_THR):
                rec = f'helyreallas {ut[g + k] - ut[g]:.1f} s'
                break
        print(f'    {rel(start):7.1f} s  {dts[g]:5.1f} s kieses  hely ({pos[0]:.2f}, {pos[1]:.2f})  '
              f'EKF-UWB a visszateresnel {jump * 100:.0f} cm, {rec}')

    # --- 2. EKF global - UWB elteres (konzisztencia, nem valodi hiba) ---
    print(f'\n[2] EKF global - UWB elteres (cm): {stats(res)}')

    # --- 3. UWB ugrasok az odometriahoz kepest (N2) ---
    speed = np.abs(loc[:, 4])
    jumps = []
    for i in range(1, len(uwb)):
        dt = ut[i] - ut[i - 1]
        if dt > a.gap:
            continue
        step = math.hypot(uwb[i, 2] - uwb[i - 1, 2], uwb[i, 3] - uwb[i - 1, 3])
        odo = float(interp(ut[i], loc[:, 0], speed)) * dt
        if step - odo > a.jump:
            jumps.append((step - odo, ut[i], uwb[i, 2], uwb[i, 3]))
    print(f'\n[3] UWB ugrasok (> {a.jump * 100:.0f} cm az odometrian felul): {len(jumps)} db, '
          f'{len(jumps) / span * 60:.1f} / perc')
    for j, t, x, y in sorted(jumps, reverse=True)[:10]:
        print(f'    {rel(t):7.1f} s  {j * 100:5.0f} cm  hely ({x:.2f}, {y:.2f})')

    # --- 4. Allo szakaszok (N1-szeru statikus adat) ---
    still = (np.abs(loc[:, 4]) < 0.005) & (np.abs(loc[:, 5]) < 0.01)
    segs = [(loc[i0, 0], loc[i1 - 1, 0]) for i0, i1 in runs(still) if loc[i1 - 1, 0] - loc[i0, 0] >= 10.0]
    print(f'\n[4] Allo szakaszok (>= 10 s): {len(segs)} db')
    for s0, s1 in segs[:20]:
        m = (ut >= s0) & (ut <= s1)
        if m.sum() < 5:
            print(f'    {rel(s0):7.1f}-{rel(s1):.1f} s  UWB minta {m.sum()} (nincs eleg)')
            continue
        xy = uwb[m, 2:4]
        dev = np.hypot(*(xy - xy.mean(0)).T)
        g = (glob[:, 0] >= s0) & (glob[:, 0] <= s1)
        gy = np.unwrap(glob[g, 3]) if g.sum() else np.zeros(1)
        print(f'    {rel(s0):7.1f}-{rel(s1):.1f} s  hely ({xy[:, 0].mean():.2f}, {xy[:, 1].mean():.2f})  '
              f'UWB szoras {math.hypot(*xy.std(0)) * 100:.1f} cm, max elteres {dev.max() * 100:.1f} cm, '
              f'elerhetoseg {100 * min(1.0, m.sum() * nominal / (s1 - s0)):.0f} %, '
              f'EKF irany valtozas {math.degrees(gy[-1] - gy[0]):+.1f} fok')

    # --- 5. Kesleltetes (N2) ---
    lat = uwb[:, 0] - uwb[:, 1]
    print('\n[5] Kesleltetes')
    if np.abs(np.median(lat)) < 10:
        print(f'    UWB fejlec -> rogzites (ms): {stats(lat, 1000.0)}')
    else:
        print('    UWB fejlec ido mas orarol jon, nem ertelmezheto')
    grid = np.arange(ut[0] + 0.5, ut[-1] - 0.5, 0.1)
    idx = np.clip(np.searchsorted(ut, grid), 1, len(ut) - 1)
    ok = np.minimum(np.abs(ut[idx] - grid), np.abs(ut[idx - 1] - grid)) < 0.5
    smooth = np.ones(10) / 10
    v_odo0 = np.convolve(interp(grid, loc[:, 0], speed), smooth, 'same')
    if ok.sum() > 100 and v_odo0[ok].std() > 0.02:
        ux, uy = interp(grid, ut, uwb[:, 2]), interp(grid, ut, uwb[:, 3])
        v_uwb = np.convolve(np.hypot(np.gradient(ux, 0.1), np.gradient(uy, 0.1)), smooth, 'same')
        best = None
        for lag in np.arange(0.0, 1.51, 0.05):
            v_odo = np.convolve(interp(grid - lag, loc[:, 0], speed), smooth, 'same')
            c = np.corrcoef(v_uwb[ok], v_odo[ok])[0, 1]
            if best is None or c > best[1]:
                best = (lag, c)
        print(f'    UWB kesese az odometriahoz kepest (sebesseg korrelacio): {best[0] * 1000:.0f} ms '
              f'(r={best[1]:.2f})')
    else:
        print('    keves mozgas a mozgasi kesleltetes becslesehez')

    # --- 6. Odometriai sodrodas: map->odom valtozasa megtett meterenkent (N2) ---
    gt = glob[:, 0]
    lx, ly = interp(gt, loc[:, 0], loc[:, 1]), interp(gt, loc[:, 0], loc[:, 2])
    lyaw = interp(gt, loc[:, 0], loc[:, 3], angle=True)
    myaw = np.unwrap(glob[:, 3]) - lyaw
    dist = np.concatenate(([0.0], np.cumsum(np.hypot(np.diff(lx), np.diff(ly)))))
    rates, yrates, scales, i = [], [], [], 0
    while True:
        j = np.searchsorted(dist, dist[i] + 2.0)
        if j >= len(dist):
            break
        L = dist[j] - dist[i]
        c, s = math.cos(myaw[i]), math.sin(myaw[i])
        dx, dy = lx[j] - lx[i], ly[j] - ly[i]
        px, py = glob[i, 1] + c * dx - s * dy, glob[i, 2] + s * dx + c * dy
        rates.append(math.hypot(glob[j, 1] - px, glob[j, 2] - py) / L)
        yrates.append(abs(math.degrees(myaw[j] - myaw[i])) / L)
        gd = math.hypot(glob[j, 1] - glob[i, 1], glob[j, 2] - glob[i, 2])
        if gd > 1.0:
            scales.append(math.hypot(dx, dy) / gd)
        i = j
    print(f'\n[6] Odometria: megtett ut {dist[-1]:.1f} m; 2 m-es szakaszokon a csak odometriaval '
          f'becsult vegpont elterese az EKF globaltol (sodrodas + UWB zaj)')
    if rates:
        print(f'    pozicio (cm/m): {stats(rates)}')
        print(f'    irany (fok/m):  {stats(yrates, 1.0)}')
    if scales:
        print(f'    elmozdulas arany odometria / EKF global (%): {stats(scales)}')

    # --- 7. Palyakovetes (N2 / N4) ---
    moving = interp(gt, loc[:, 0], speed) > 0.02
    if a.path:
        ref = np.array([[float(v) for v in p.split(',')] for p in a.path.split(';')])
        dev = [polyline_dist(glob[k, 1:3], ref) for k in np.where(moving)[0]]
        devu = [polyline_dist(uwb[k, 2:4], ref) for k in range(len(uwb))
                if float(interp(ut[k], loc[:, 0], speed)) > 0.02]
        print(f'\n[7] Elteres a megadott palyatol (cm), menet kozben:\n    EKF: {stats(dev)}\n    UWB: {stats(devu)}')
    plans = [p for p in d['plan'] if lo <= p[0] <= hi]
    if plans:
        pt = np.array([p[0] for p in plans])
        dev = []
        for k in np.where(moving)[0]:
            n = np.searchsorted(pt, gt[k]) - 1
            if n >= 0 and gt[k] - pt[n] < 5.0:
                dev.append(polyline_dist(glob[k, 1:3], plans[n][1]))
        print(f'\n[7] Elteres a Nav2 globalis tervtol (cm), menet kozben: {stats(dev)}')

    # --- 8. Nav2 epizodok (N4) ---
    bt = [e for e in d['bt'] if lo <= e[0] <= hi]
    eps, cur = [], None
    for t, name, prev, now in bt:
        if name == 'NavigateRecovery' and now == 'RUNNING' and prev == 'IDLE':
            cur = {'t0': t, 'rec': 0}
        elif cur and name == 'RecoveryFallback' and now == 'RUNNING' and prev == 'IDLE':
            cur['rec'] += 1
        elif cur and name == 'NavigateRecovery' and now in ('SUCCESS', 'FAILURE', 'IDLE'):
            cur['t1'], cur['res'] = t, ('MEGSZAKITVA' if now == 'IDLE' else now)
            eps.append(cur)
            cur = None
    if eps:
        print(f'\n[8] Nav2 celok: {len(eps)} db, sikeres {sum(e["res"] == "SUCCESS" for e in eps)}')
        for e in eps:
            p = [pl for pl in plans if e['t0'] <= pl[0] <= e['t1']]
            g = (glob[:, 0] >= e['t0']) & (glob[:, 0] <= e['t1'])
            path = float(np.hypot(*np.diff(glob[g, 1:3], axis=0).T).sum()) if g.sum() > 1 else 0.0
            k = min(np.searchsorted(gt, e['t1']), len(gt) - 1)
            line = (f'    {rel(e["t0"]):7.1f} s  {e["t1"] - e["t0"]:5.1f} s  {e["res"]:<11} '
                    f'ut {path:.1f} m, helyreallitas {e["rec"]}')
            if p:
                goal, gyaw = p[-1][1][-1], p[-1][2]
                dyaw = math.degrees(math.atan2(math.sin(glob[k, 3] - gyaw), math.cos(glob[k, 3] - gyaw)))
                line += (f', cel ({goal[0]:.2f}, {goal[1]:.2f}): vegso EKF hiba '
                         f'{math.hypot(*(glob[k, 1:3] - goal)) * 100:.0f} cm, {dyaw:+.0f} fok')
            print(line)


if __name__ == '__main__':
    main()
