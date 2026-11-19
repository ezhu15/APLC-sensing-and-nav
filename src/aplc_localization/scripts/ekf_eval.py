#!/usr/bin/env python3
"""Evaluate the EKF against Gazebo ground truth.

  ekf_eval run      run the test matrix (fresh simulation per run), then analyze
  ekf_eval analyze  analyze bags recorded earlier
  ekf_eval quest-run      Quest world: run cases a-g (simulated Quest + EKF 2), then analyze
  ekf_eval quest-analyze  analyze Quest-world bags recorded earlier
                          (bags eval_bags/quest/, results docs/simulate_quest_results.md
                          and docs/simulate_quest_results/*.png; see docs/simulate_quest.md)

Run from the repository root (defaults are relative to it):
  bags    eval_bags/                      (gitignored)
  results docs/localization/results/      (summary.md + PNG plots)

Each run: launch the simulation headless with the case's gyro bias, EKF config and
Gazebo seed; record wheel odometry, /odometry/filtered, /imu and /ground_truth/odom;
drive the test with ekf_eval_drive; shut down.

Analysis: t0 = the first instant all three pose sources publish (robot at rest). Each
source is re-expressed relative to its own pose at t0 (position and yaw), because ground
truth is world-referenced and the EKF's heading drifts from launch. Estimates are
interpolated to the ground-truth timestamps and compared in x, y and yaw.
Ground truth is only ever read here, never by the EKF.
"""

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

TOPICS = {
    'wheel': '/diff_drive_controller/odom',
    'ekf': '/odometry/filtered',
    'truth': '/ground_truth/odom',
}
RECORD = list(TOPICS.values()) + ['/imu']
SPAWN = {'door': {'x': '-1.2', 'y': '3.5', 'z': '0.50', 'yaw': '0.0'}}   # inside, facing the door
BIAS_DEG = {'0': 0.0, '0.1': 0.1, '1': 1.0}   # gyro bias magnitude per axis, deg/s


# ----------------------------------------------------------------------------- running

def cases(tests, repeats, seed0, door_bag):
    out = []
    for test in tests:
        if test == 'door' and not door_bag:
            print(f'skipping door: no --door-bag (record one first, see docs/localization/ekf.md)')
            continue
        variants = [(b, False) for b in BIAS_DEG] + ([('0.1', True)] if test == 'door' else [])
        for bias, ax in variants:
            for r in range(repeats):
                seed = seed0 + r
                name = f'{test}_gyro{bias}_ax{"on" if ax else "off"}_s{seed}'
                out.append(dict(name=name, test=test, gyro_bias_deg=BIAS_DEG[bias], bias_label=bias,
                                ax=ax, seed=seed))
    return out


def ax_on_config(bags_dir):
    """Copy of the installed ekf.yaml with forward acceleration (ax) fused from the IMU."""
    import yaml
    from ament_index_python.packages import get_package_share_directory
    src = os.path.join(get_package_share_directory('aplc_localization'), 'config', 'ekf.yaml')
    cfg = yaml.safe_load(open(src))
    cfg['ekf_filter_node']['ros__parameters']['imu0_config'][12] = True
    path = os.path.join(bags_dir, 'ekf_ax_on.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump(cfg, f)
    return path


def stop(proc, sig=signal.SIGINT, timeout=20):
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, sig)
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
    except ProcessLookupError:
        pass


def wait_for_line(log_path, proc, text, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if proc.poll() is not None:
            raise RuntimeError(f'simulation exited early, see {log_path}')
        with open(log_path, errors='replace') as f:
            if text in f.read():
                return
        time.sleep(0.5)
    raise RuntimeError(f'timed out waiting for "{text}", see {log_path}')


def run_case(case, args, ax_config):
    bag = os.path.join(args.bags, case['name'])
    if os.path.exists(bag):
        if not args.overwrite:
            print(f'  {case["name"]}: bag exists, skipping (use --overwrite)')
            return
        subprocess.run(['rm', '-rf', bag], check=True)
    env = dict(os.environ, GZ_PARTITION=f'ekf_eval_{os.getpid()}_{case["name"]}')
    launch = ['ros2', 'launch', 'aplc_gazebo', 'world.launch.py', 'gui:=false', 'camera:=false',
              'rviz:=false', f'seed:={case["seed"]}',
              f'imu_gyro_bias:={math.radians(case["gyro_bias_deg"]):.6f}']
    if case['ax']:
        launch.append(f'ekf_config:={ax_config}')
    for k, v in SPAWN.get(case['test'], {}).items():
        launch.append(f'{k}:={v}')
    drive = ['ros2', 'run', 'aplc_localization', 'ekf_eval_drive',
             {'stationary': 'stationary', 'square': 'square', 'door': 'replay'}[case['test']]]
    if case['test'] == 'door':
        drive += ['--bag', os.path.abspath(args.door_bag)]

    log = os.path.join(args.bags, f'{case["name"]}.log')
    print(f'  {case["name"]}: launching')
    with open(log, 'w') as logf:
        sim = subprocess.Popen(launch, stdout=logf, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        rec = None
        try:
            wait_for_line(log, sim, 'Configured and activated diff_drive_controller', 240)
            rec = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap', '-o', bag] + RECORD,
                                   stdout=logf, stderr=subprocess.STDOUT, env=env, start_new_session=True)
            time.sleep(3.0)   # let the recorder subscribe before the robot moves
            print(f'  {case["name"]}: driving ({case["test"]})')
            subprocess.run(drive, env=env, check=True, stdout=logf, stderr=subprocess.STDOUT,
                           timeout=args.run_timeout)
        finally:
            if rec:
                stop(rec)
            stop(sim)
    with open(os.path.join(bag, 'case.json'), 'w') as f:
        json.dump(case, f, indent=1)
    print(f'  {case["name"]}: done')


# ----------------------------------------------------------------------------- analysis

def read_bag(path):
    import numpy as np
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TOPICS.values())))
    by_topic = {t: [] for t in TOPICS.values()}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        m = deserialize_message(data, Odometry)
        p, q = m.pose.pose.position, m.pose.pose.orientation
        by_topic[topic].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y,
                                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
    out = {}
    for key, topic in TOPICS.items():
        a = np.array(sorted(by_topic[topic]))
        if len(a) < 2:
            raise RuntimeError(f'{path}: no data on {topic}')
        a[:, 3] = np.unwrap(a[:, 3])
        out[key] = a
    return out


def rezero(a, t0):
    """Pose relative to the pose at t0: rotate by -yaw0 about the t0 position."""
    import numpy as np
    x0, y0, yaw0 = (np.interp(t0, a[:, 0], a[:, i]) for i in (1, 2, 3))
    c, s = math.cos(-yaw0), math.sin(-yaw0)
    dx, dy = a[:, 1] - x0, a[:, 2] - y0
    return np.column_stack([a[:, 0] - t0, c * dx - s * dy, s * dx + c * dy, a[:, 3] - yaw0])


def load_run(path):
    """Bag -> poses relative to t0, plus how long all sources overlap."""
    case = json.load(open(os.path.join(path, 'case.json')))
    raw = read_bag(path)
    t0 = max(a[0, 0] for a in raw.values())
    t1 = min(a[-1, 0] for a in raw.values())
    rel = {k: rezero(a[a[:, 0] >= t0 - 0.1], t0) for k, a in raw.items()}
    return case, rel, t1 - t0


def analyze_run(case, rel, duration):
    """Errors over [0, duration] s. Runs of one test share a duration so they compare."""
    import numpy as np
    truth = rel['truth'][(rel['truth'][:, 0] >= 0) & (rel['truth'][:, 0] <= duration)]
    t = truth[:, 0]
    res = {'case': case, 't': t, 'truth': truth, 'est': {}, 'metrics': {}}
    for k in ('wheel', 'ekf'):
        e = np.column_stack([t] + [np.interp(t, rel[k][:, 0], rel[k][:, i]) for i in (1, 2, 3)])
        pos_err = np.hypot(e[:, 1] - truth[:, 1], e[:, 2] - truth[:, 2])
        # Both headings are unwrapped, so this is the accumulated error (it can exceed 180 deg).
        yaw_err = np.degrees(e[:, 3] - truth[:, 3])
        res['est'][k] = e
        res['metrics'][k] = {
            'final_pos': float(pos_err[-1]), 'rms_pos': float(np.sqrt(np.mean(pos_err ** 2))),
            'max_pos': float(pos_err.max()), 'final_yaw': float(yaw_err[-1]),
            'max_yaw': float(np.abs(yaw_err).max()), 'yaw_err': yaw_err,
        }
    res['duration'] = float(t[-1])
    res['path_len'] = float(np.sum(np.hypot(np.diff(truth[:, 1]), np.diff(truth[:, 2]))))
    return res


def label(case):
    return f'EKF, gyro bias {case["bias_label"]} deg/s' + (', ax on' if case['ax'] else '')


def plots(runs, out_dir):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    colors = {'0': 'tab:green', '0.1': 'tab:blue', '1': 'tab:red'}
    for test in sorted({r['case']['test'] for r in runs}):
        rs = sorted([r for r in runs if r['case']['test'] == test],
                    key=lambda r: (r['case']['ax'], BIAS_DEG[r['case']['bias_label']], r['case']['seed']))
        first_seed = min(r['case']['seed'] for r in rs)
        fig, ax = plt.subplots(figsize=(7, 3.4), dpi=80)
        wheel_shown = False
        for r in rs:
            c = r['case']
            style = '--' if c['ax'] else '-'
            lw = 1.4 if c['seed'] == first_seed else 0.6
            lab = label(c) if c['seed'] == first_seed else None
            ax.plot(r['t'], r['metrics']['ekf']['yaw_err'], style, color=colors[c['bias_label']], lw=lw, label=lab)
            if not wheel_shown and c['seed'] == first_seed:
                ax.plot(r['t'], r['metrics']['wheel']['yaw_err'], color='0.35', lw=1.4, label='wheel odometry only')
                wheel_shown = True
        ax.axhline(0, color='k', lw=0.5)
        ax.set_xlabel('time since start (s)')
        ax.set_ylabel('heading error (deg)')
        ax.set_title(f'{test}: heading error vs ground truth')
        ax.legend(fontsize=7, loc='best')
        ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, f'{test}_heading_error.png'))
        plt.close(fig)

        if test == 'stationary':
            continue
        fig, ax = plt.subplots(figsize=(5.2, 5.0), dpi=80)
        ref = next(r for r in rs if r['case']['seed'] == first_seed)
        ax.plot(ref['truth'][:, 1], ref['truth'][:, 2], 'k', lw=2.2, label='ground truth')
        ax.plot(ref['est']['wheel'][:, 1], ref['est']['wheel'][:, 2], color='0.45', lw=1.2, label='wheel odometry only')
        for r in rs:
            if r['case']['seed'] != first_seed:
                continue
            c = r['case']
            ax.plot(r['est']['ekf'][:, 1], r['est']['ekf'][:, 2], '--' if c['ax'] else '-',
                    color=colors[c['bias_label']], lw=1.2, label=label(c))
        ax.plot(0, 0, 'ko', ms=5)
        ax.set_aspect('equal', adjustable='datalim')
        ax.set_xlabel('x from start (m)')
        ax.set_ylabel('y from start (m)')
        ax.set_title(f'{test}: path, start pose = origin, heading +x')
        ax.legend(fontsize=7, loc='best')
        ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, f'{test}_path.png'))
        plt.close(fig)


def summary(runs, out_dir):
    lines = [
        '# EKF evaluation results',
        '',
        'Generated by `ros2 run aplc_localization ekf_eval`. Errors are against Gazebo ground',
        'truth, with every source re-expressed relative to its own pose at the start. Position',
        'errors in metres, yaw errors in degrees. "wheel" = wheel odometry only; "EKF" =',
        '/odometry/filtered.',
        '',
        '| Test | Gyro bias (deg/s) | ax | Seed | Duration (s) | Path (m) | Estimator | Final pos | RMS pos | Max pos | Final yaw | Max yaw |',
        '|---|---|---|---|---|---|---|---|---|---|---|---|',
    ]
    order = {'stationary': 0, 'square': 1, 'door': 2}
    for r in sorted(runs, key=lambda r: (order.get(r['case']['test'], 9), r['case']['ax'],
                                         BIAS_DEG[r['case']['bias_label']], r['case']['seed'])):
        c = r['case']
        for k, name in (('wheel', 'wheel'), ('ekf', '**EKF**')):
            m = r['metrics'][k]
            lines.append(f'| {c["test"]} | {c["bias_label"]} | {"on" if c["ax"] else "off"} | {c["seed"]} | '
                         f'{r["duration"]:.1f} | {r["path_len"]:.2f} | {name} | {m["final_pos"]:.3f} | '
                         f'{m["rms_pos"]:.3f} | {m["max_pos"]:.3f} | {m["final_yaw"]:+.2f} | {m["max_yaw"]:.2f} |')
    lines += ['', 'Plots: `*_heading_error.png` (heading error over time) and `*_path.png` (x-y path).', '']
    with open(os.path.join(out_dir, 'summary.md'), 'w') as f:
        f.write('\n'.join(lines))
    return '\n'.join(lines)


def analyze(args):
    loaded = []
    for name in sorted(os.listdir(args.bags)):
        path = os.path.join(args.bags, name)
        if os.path.isfile(os.path.join(path, 'case.json')):
            loaded.append(load_run(path))
    if not loaded:
        sys.exit(f'no evaluated runs in {args.bags}')
    # Recording length varies by a second or two with startup timing; cut every run of a
    # test to the shortest one so "final" errors are taken at the same elapsed time.
    common = {}
    for case, _rel, dur in loaded:
        common[case['test']] = min(common.get(case['test'], dur), dur)
    runs = [analyze_run(case, rel, common[case['test']]) for case, rel, _dur in loaded]
    os.makedirs(args.results, exist_ok=True)
    plots(runs, args.results)
    print(summary(runs, args.results))
    print(f'\nwrote {args.results}/summary.md and plots')


# ----------------------------------------------------------------------------- Quest world

# Cases (docs/simulate_quest.md): name, gyro bias (rad/s), Quest on, 10 s dropout mid-drive.
QUEST_CASES = [
    ('a', 0.0, True, False),
    ('b', 0.001745, False, False),
    ('c', 0.001745, True, False),
    ('d', 0.001745, True, True),
    ('e', 0.017453, False, False),
    ('f', 0.017453, True, False),
    ('g', 0.017453, True, True),
]
QUEST_TOPICS = {
    'wheel': '/diff_drive_controller/odom',
    'ekf1': '/odometry/filtered',
    'ekf2': '/odometry/map',
    'truth': '/ground_truth/odom',
}
QUEST_POSE_TOPIC = '/quest/robot_pose'
QUEST_RECORD = list(QUEST_TOPICS.values()) + [QUEST_POSE_TOPIC, '/imu']
# Start pose in the map (spawn room 8120258E, floor 3.2 m): the loop drive (2 laps of a
# rounded square, about 98 s) stays at least 0.65 m from every wall from here.
QUEST_SPAWN = {'x': -2.95, 'y': -0.9, 'floor_z': 3.2, 'yaw': 0.0}
ROBOT_RADIUS = 0.41      # m, circumscribed radius of the robot incl. wheels (wall clearance)
RECOVERED = 0.1          # m, EKF 2 position error that counts as recovered after a dropout


def quest_run_case(case, args):
    name, bias, quest, dropout = case
    bag = os.path.join(args.bags, f'case_{name}')
    if os.path.exists(bag):
        if not args.overwrite:
            print(f'  case {name}: bag exists, skipping (use --overwrite)')
            return
        subprocess.run(['rm', '-rf', bag], check=True)
    env = dict(os.environ, GZ_PARTITION=f'ekf_eval_quest_{os.getpid()}_{name}')
    # Fresh launch per case. The same Gazebo seed gives every case the same IMU noise and
    # the same sign of the gyro bias; the same Quest seed gives the same Quest noise.
    launch = ['ros2', 'launch', 'aplc_bringup', 'quest_sim.launch.py', 'gui:=false', 'rviz:=false',
              f'quest:={"true" if quest else "false"}', f'imu_gyro_bias:={bias}',
              f'seed:={args.seed}', f'quest_seed:={args.seed}'] + \
             [f'{k}:={v}' for k, v in QUEST_SPAWN.items()]
    drive = ['ros2', 'run', 'aplc_localization', 'ekf_eval_drive', 'loop', '--laps', '2']
    if dropout:
        drive += ['--dropout-at', str(args.dropout_at), '--dropout-seconds', str(args.dropout_seconds)]
    log = os.path.join(args.bags, f'case_{name}.log')
    print(f'  case {name}: bias {bias} rad/s, Quest {"on" if quest else "off"}'
          f'{", dropout" if dropout else ""}: launching')
    with open(log, 'w') as logf:
        sim = subprocess.Popen(launch, stdout=logf, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        rec = None
        try:
            wait_for_line(log, sim, 'Configured and activated diff_drive_controller', 240)
            rec = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap', '-o', bag] + QUEST_RECORD,
                                   stdout=logf, stderr=subprocess.STDOUT, env=env, start_new_session=True)
            time.sleep(3.0)
            print(f'  case {name}: driving')
            subprocess.run(drive, env=env, check=True, stdout=logf, stderr=subprocess.STDOUT,
                           timeout=args.run_timeout)
        finally:
            if rec:
                stop(rec)
            stop(sim)
    with open(os.path.join(bag, 'case.json'), 'w') as f:
        json.dump(dict(name=name, gyro_bias=bias, quest=quest, dropout=dropout, seed=args.seed,
                       dropout_at=args.dropout_at if dropout else None,
                       dropout_seconds=args.dropout_seconds if dropout else None, spawn=QUEST_SPAWN), f, indent=1)
    print(f'  case {name}: done')


def quest_read_bag(path):
    import numpy as np
    import rosbag2_py
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions('', ''))
    odom = {t: [] for t in QUEST_TOPICS.values()}
    quest, imu = [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic in odom:
            m = deserialize_message(data, Odometry)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            odom[topic].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z,
                                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
        elif topic == QUEST_POSE_TOPIC:
            m = deserialize_message(data, PoseWithCovarianceStamped)
            quest.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        elif topic == '/imu':
            m = deserialize_message(data, Imu)
            imu.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.angular_velocity.z))
    out = {}
    for key, topic in QUEST_TOPICS.items():
        a = np.array(sorted(odom[topic]))
        if len(a) >= 2:
            a[:, 4] = np.unwrap(a[:, 4])   # heading never wraps at 180 deg
            out[key] = a
    return out, np.array(sorted(quest)), np.array(sorted(imu))


def place(a, spawn):
    """EKF 1 (frame odom) in the map using only the fixed spawn offset."""
    import numpy as np
    c, s = math.cos(spawn['yaw']), math.sin(spawn['yaw'])
    return np.column_stack([a[:, 0], spawn['x'] + c * a[:, 1] - s * a[:, 2], spawn['y'] + s * a[:, 1] + c * a[:, 2],
                            spawn['floor_z'] + a[:, 3], a[:, 4] + spawn['yaw']])


def room_walls(spawn):
    """Wall segments (x0, y0, x1, y1) of the captured room containing the spawn point."""
    from ament_index_python.packages import get_package_share_directory
    model = os.path.join(get_package_share_directory('aplc_gazebo'), 'models', 'aplc_rooms')
    anchors = json.load(open(os.path.join(model, 'anchors.json')))['anchors']

    def verts(name):
        with open(os.path.join(model, 'meshes', f'{name}.obj')) as f:
            return [tuple(map(float, line.split()[1:4])) for line in f if line.startswith('v ')]
    room = None
    for a in anchors:
        if 'FLOOR' in a['labels']:
            v = verts(a['name'])
            xs, ys, zs = zip(*v)
            if min(xs) <= spawn['x'] <= max(xs) and min(ys) <= spawn['y'] <= max(ys) \
                    and abs(max(zs) - spawn['floor_z']) < 0.3:
                room = a['room_uuid']
    walls = []
    for a in anchors:
        if a['room_uuid'] == room and 'WALL_FACE' in a['labels']:
            pts = sorted({(round(x, 3), round(y, 3)) for x, y, _z in verts(a['name'])})
            p, q = max(((p, q) for p in pts for q in pts), key=lambda pq: math.dist(*pq))
            walls.append((p[0], p[1], q[0], q[1]))
    return walls


def clearance(xy, walls):
    """Smallest distance (m) from any path point to any wall segment."""
    import numpy as np
    best = np.inf
    for x0, y0, x1, y1 in walls:
        d = np.array([x1 - x0, y1 - y0])
        t = np.clip(((xy[:, 0] - x0) * d[0] + (xy[:, 1] - y0) * d[1]) / max(d @ d, 1e-12), 0, 1)
        best = min(best, float(np.hypot(xy[:, 0] - x0 - t * d[0], xy[:, 1] - y0 - t * d[1]).min()))
    return best


def quest_analyze_run(path):
    import numpy as np
    case = json.load(open(os.path.join(path, 'case.json')))
    raw, quest, imu = quest_read_bag(path)
    raw['ekf1_odom'] = raw['ekf1']                      # frame odom, for map -> odom
    raw['ekf1'] = place(raw['ekf1'], case['spawn'])
    est_keys = ['ekf1'] + (['ekf2'] if 'ekf2' in raw else [])
    t0 = max(raw[k][0, 0] for k in ['truth'] + est_keys)        # all sources publishing
    t1 = min(raw[k][-1, 0] for k in ['truth'] + est_keys)
    truth = raw['truth'][(raw['truth'][:, 0] >= t0) & (raw['truth'][:, 0] <= t1)]
    t = truth[:, 0]
    res = dict(case=case, t=t - t0, truth=truth, est={}, m={}, t0=t0)
    for k in est_keys:
        e = np.column_stack([t] + [np.interp(t, raw[k][:, 0], raw[k][:, i]) for i in (1, 2, 3, 4)])
        pos = np.hypot(e[:, 1] - truth[:, 1], e[:, 2] - truth[:, 2])
        yaw = np.degrees(e[:, 4] - truth[:, 4])
        yaw -= 360.0 * np.round(yaw[0] / 360.0)   # start in (-180, 180]; never wrapped after
        res['est'][k] = e
        res['m'][k] = dict(pos=pos, yaw=yaw)
    # Gyro z while at rest before the drive (lead-in): the measured bias, with its sign.
    rest = imu[(imu[:, 0] >= t0) & (imu[:, 0] <= t0 + 1.5)]
    res['gyro_bias_meas'] = math.degrees(float(rest[:, 1].mean())) if len(rest) else float('nan')
    res['path_len'] = float(np.sum(np.hypot(np.diff(truth[:, 1]), np.diff(truth[:, 2]))))
    res['clearance'] = clearance(truth[:, 1:3], room_walls(case['spawn'])) - ROBOT_RADIUS
    res['dropout'] = None
    if case['dropout'] and len(quest) > 1:
        gaps = np.diff(quest)
        i = int(np.argmax(gaps))
        if gaps[i] > 1.0:
            d0, d1 = quest[i] - t0, quest[i + 1] - t0
            pos2 = res['m']['ekf2']['pos']
            inside = (res['t'] >= d0) & (res['t'] <= d1)
            after = res['t'] >= d1
            # Recovered: below RECOVERED and staying there for 1 s.
            rec = None
            ta, pa = res['t'][after], pos2[after]
            for j in range(len(ta)):
                window = pa[(ta >= ta[j]) & (ta <= ta[j] + 1.0)]
                if ta[-1] - ta[j] >= 1.0 and np.all(window < RECOVERED):
                    rec = float(ta[j] - d1)
                    break
            res['dropout'] = dict(start=float(d0), end=float(d1), max_pos=float(pos2[inside].max()),
                                  max_yaw=float(np.abs(res['m']['ekf2']['yaw'][inside]).max()),
                                  recover=rec, jump=map_odom_jump(raw, t0 + d1))
    return res


def map_odom_jump(raw, t_return):
    """Change of map -> odom (= EKF 2 map pose * inverse of EKF 1 odom pose) across the
    Quest's return: from just before it to 1 s after. Returns (map -> odom translation change
    m, its rotation change deg, resulting jump of the robot's map position m). The
    translation is measured at the odom origin (the spawn point), so a rotation correction
    moves it by about distance x angle; the robot jump is what a route follower sees."""
    import numpy as np

    def pose(key, t):
        a = raw[key]
        return [float(np.interp(t, a[:, 0], a[:, i])) for i in (1, 2, 4)]

    def map_odom(t):
        mx, my, myaw = pose('ekf2', t)
        ox, oy, oyaw = pose('ekf1_odom', t)
        yaw = myaw - oyaw
        c, s = math.cos(yaw), math.sin(yaw)
        return mx - (c * ox - s * oy), my - (s * ox + c * oy), yaw
    a, b = map_odom(t_return - 0.1), map_odom(t_return + 1.0)
    ox, oy, _ = pose('ekf1_odom', t_return + 1.0)

    def apply(T):
        c, s = math.cos(T[2]), math.sin(T[2])
        return T[0] + c * ox - s * oy, T[1] + s * ox + c * oy
    pa, pb = apply(a), apply(b)
    return math.hypot(b[0] - a[0], b[1] - a[1]), math.degrees(b[2] - a[2]), math.hypot(pb[0] - pa[0], pb[1] - pa[1])


def quest_plot(r, out_dir):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    c = r['case']
    fig, (ax0, ax1, ax2) = plt.subplots(1, 3, figsize=(13, 4.2), dpi=80,
                                        gridspec_kw={'width_ratios': [1.1, 1, 1]})
    for x0, y0, x1, y1 in room_walls(c['spawn']):
        ax0.plot([x0, x1], [y0, y1], color='0.6', lw=2)
    ax0.plot(r['truth'][:, 1], r['truth'][:, 2], 'k', lw=2.4, label='truth')
    ax0.plot(r['est']['ekf1'][:, 1], r['est']['ekf1'][:, 2], '--', color='tab:blue', lw=1.3, label='EKF 1 only')
    if 'ekf2' in r['est']:
        ax0.plot(r['est']['ekf2'][:, 1], r['est']['ekf2'][:, 2], color='tab:green', lw=1.0, label='EKF 2 (Quest)')
    d = r['dropout']
    if d:
        sel = (r['t'] >= d['start']) & (r['t'] <= d['end'])
        ax0.plot(r['truth'][sel, 1], r['truth'][sel, 2], color='tab:orange', lw=4, alpha=0.5, label='truth during dropout')
    ax0.plot(r['truth'][0, 1], r['truth'][0, 2], 'ko', ms=5)
    ax0.set_aspect('equal', adjustable='datalim')
    ax0.set_xlabel('map x (m)')
    ax0.set_ylabel('map y (m)')
    ax0.set_title('path in the map')
    ax0.legend(fontsize=7, loc='best')
    for ax, key, ylabel in ((ax1, 'pos', 'position error (m)'), (ax2, 'yaw', 'heading error (deg)')):
        ax.plot(r['t'], r['m']['ekf1'][key], '--', color='tab:blue', lw=1.3, label='EKF 1 only')
        if 'ekf2' in r['m']:
            ax.plot(r['t'], r['m']['ekf2'][key], color='tab:green', lw=1.0, label='EKF 2 (Quest)')
        if d:
            ax.axvspan(d['start'], d['end'], color='tab:orange', alpha=0.2, label='Quest dropout')
        ax.axhline(0, color='k', lw=0.5)
        ax.set_xlabel('time since start (s)')
        ax.set_ylabel(ylabel)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7, loc='best')
    ax1.set_title('position error vs truth')
    ax2.set_title('heading error vs truth (not wrapped)')
    fig.suptitle(quest_label(c), fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, f'case_{c["name"]}.png'))
    plt.close(fig)


def quest_label(c):
    return (f'case {c["name"]}: gyro bias {math.degrees(c["gyro_bias"]):.1f} deg/s, Quest '
            f'{"on" if c["quest"] else "off"}' + (f', {c["dropout_seconds"]:.0f} s dropout' if c['dropout'] else ''))


def quest_summary(runs, out_md, plot_dir):
    rel_plots = os.path.relpath(plot_dir, os.path.dirname(out_md))
    r0 = runs[0]
    L = [
        '# Simulated Quest: evaluation results',
        '',
        'Generated by `ros2 run aplc_localization ekf_eval quest-run` (method and how to run:',
        '[simulate_quest.md](simulate_quest.md)).',
        '',
        f'- Every case is a fresh launch of `quest_sim.launch.py` (Gazebo seed and Quest noise seed '
        f'{r0["case"]["seed"]}), so each starts from zero error and gets the same IMU noise, the same '
        'gyro bias sign and the same Quest noise.',
        f'- Same scripted drive in every case (`ekf_eval_drive loop`): two laps of a rounded square, '
        f'{r0["path_len"]:.1f} m in {r0["t"][-1]:.0f} s, starting at map ({r0["case"]["spawn"]["x"]}, '
        f'{r0["case"]["spawn"]["y"]}). Closest approach of the robot body to a wall: '
        f'{min(r["clearance"] for r in runs):.2f} m.',
        '- Errors are against Gazebo ground truth in the map frame, sampled at the truth rate. EKF 1 '
        '(wheels + IMU, frame odom) is placed in the map with only the fixed spawn offset; EKF 2 is '
        '/odometry/map. Position in metres, heading in degrees.',
        '- **Total error** = error vs truth at each moment since the start (mean and max of its size, and '
        'the final value). **Change during the run** = final error minus the error at the start; with a '
        'fresh launch the start error is near zero, so the two finals are close. Heading error is not '
        'wrapped at 180 deg.',
        '',
        '## Total error vs ground truth',
        '',
        '| Case | Gyro bias (deg/s, measured) | Quest | Dropout | Estimator | Pos mean | Pos max | Pos final | '
        'Heading mean | Heading max | Heading final |',
        '|---|---|---|---|---|---|---|---|---|---|---|',
    ]
    for r in runs:
        c = r['case']
        for k, name in (('ekf1', 'EKF 1 only'), ('ekf2', '**EKF 2**')):
            if k not in r['m']:
                continue
            p, y = r['m'][k]['pos'], r['m'][k]['yaw']
            L.append(f'| {c["name"]} | {math.degrees(c["gyro_bias"]):.1f} ({r["gyro_bias_meas"]:+.3f}) | '
                     f'{"on" if c["quest"] else "off"} | {"10 s" if c["dropout"] else "-"} | {name} | '
                     f'{p.mean():.3f} | {p.max():.3f} | {p[-1]:.3f} | {abs(y).mean():.2f} | {abs(y).max():.2f} | '
                     f'{y[-1]:+.2f} |')
    L += ['', '## Change during the run (final minus start)', '',
          '| Case | Estimator | Position error change (m) | Heading error change (deg) |', '|---|---|---|---|']
    for r in runs:
        for k, name in (('ekf1', 'EKF 1 only'), ('ekf2', 'EKF 2')):
            if k in r['m']:
                p, y = r['m'][k]['pos'], r['m'][k]['yaw']
                L.append(f'| {r["case"]["name"]} | {name} | {p[-1] - p[0]:+.3f} | {y[-1] - y[0]:+.2f} |')
    drops = [r for r in runs if r['dropout']]
    if drops:
        L += ['', '## Dropout cases (EKF 2)', '',
              f'Recovery = time after the Quest returns until the position error is below {RECOVERED} m and '
              'stays there for 1 s. Jumps are taken from just before the Quest returns to 1 s after (so they '
              'include about 1 s of Quest noise): map -> odom change (translation at the odom origin, which '
              'is the spawn point, and rotation), and the resulting jump of the robot position in the map.',
              '',
              '| Case | Dropout (s since start) | Max pos error during | Max heading error during | '
              'Recovery time | map -> odom jump | Robot position jump |', '|---|---|---|---|---|---|---|']
        for r in drops:
            d = r['dropout']
            if d['max_pos'] < RECOVERED and d['recover'] == 0.0:
                rec = f'- (stayed below {RECOVERED} m)'
            else:
                rec = f'{d["recover"]:.2f} s' if d['recover'] is not None else 'not recovered'
            L.append(f'| {r["case"]["name"]} | {d["start"]:.1f} - {d["end"]:.1f} | {d["max_pos"]:.3f} m | '
                     f'{d["max_yaw"]:.2f} deg | {rec} | {d["jump"][0]:.3f} m, {d["jump"][1]:+.2f} deg | '
                     f'{d["jump"][2]:.3f} m |')
    L += ['', '## Plots', '', 'Each plot: path in the map (truth, EKF 1 only, EKF 2; room walls in grey), '
          'position error and heading error over time, Quest dropout shaded.', '']
    for r in runs:
        L += [f'### {quest_label(r["case"])}', '', f'![case {r["case"]["name"]}]({rel_plots}/case_{r["case"]["name"]}.png)', '']
    with open(out_md, 'w') as f:
        f.write('\n'.join(L))
    return '\n'.join(L)


def quest_analyze(args):
    runs = []
    for name in sorted(os.listdir(args.bags)):
        path = os.path.join(args.bags, name)
        if name.startswith('case_') and os.path.isfile(os.path.join(path, 'case.json')):
            runs.append(quest_analyze_run(path))
    if not runs:
        sys.exit(f'no Quest cases in {args.bags}')
    os.makedirs(args.plots, exist_ok=True)
    for r in runs:
        quest_plot(r, args.plots)
    print(quest_summary(runs, args.results, args.plots))
    print(f'\nwrote {args.results} and {args.plots}/')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    for name in ('quest-run', 'quest-analyze'):
        p = sub.add_parser(name, help='simulated Quest + EKF 2 cases a-g in the Quest world')
        p.add_argument('--bags', default='eval_bags/quest')
        p.add_argument('--results', default='docs/simulate_quest_results.md')
        p.add_argument('--plots', default='docs/simulate_quest_results')
    q = sub.choices['quest-run']
    q.add_argument('--cases', default='abcdefg', help='which of the cases a-g to run')
    q.add_argument('--seed', type=int, default=1, help='Gazebo and Quest noise seed (same for every case)')
    q.add_argument('--dropout-at', type=float, default=45.0, help='seconds into the drive')
    q.add_argument('--dropout-seconds', type=float, default=10.0)
    q.add_argument('--run-timeout', type=float, default=600)
    q.add_argument('--overwrite', action='store_true', help='re-run cases whose bag already exists')
    for name in ('run', 'analyze'):
        p = sub.add_parser(name)
        p.add_argument('--bags', default='eval_bags')
        p.add_argument('--results', default='docs/localization/results')
    r = sub.choices['run']
    r.add_argument('--tests', default='stationary,square,door', help='comma list: stationary,square,door')
    r.add_argument('--door-bag', default='eval_bags/door_to_car_cmd', help='cmd_vel bag for the door test')
    r.add_argument('--repeats', type=int, default=1, help='runs per case with seeds seed..seed+N-1')
    r.add_argument('--seed', type=int, default=1)
    r.add_argument('--run-timeout', type=float, default=900)
    r.add_argument('--overwrite', action='store_true', help='re-run cases whose bag already exists')
    args = ap.parse_args()

    if args.cmd in ('quest-run', 'quest-analyze'):
        if args.cmd == 'quest-run':
            os.makedirs(args.bags, exist_ok=True)
            todo = [c for c in QUEST_CASES if c[0] in args.cases]
            for i, case in enumerate(todo, 1):
                print(f'[{i}/{len(todo)}]')
                quest_run_case(case, args)
        quest_analyze(args)
        return
    if args.cmd == 'run':
        os.makedirs(args.bags, exist_ok=True)
        door_bag = args.door_bag if os.path.exists(args.door_bag) else None
        todo = cases([t.strip() for t in args.tests.split(',') if t.strip()], args.repeats, args.seed, door_bag)
        ax_config = ax_on_config(args.bags) if any(c['ax'] for c in todo) else None
        print(f'{len(todo)} runs')
        for i, case in enumerate(todo, 1):
            print(f'[{i}/{len(todo)}]')
            run_case(case, args, ax_config)
    analyze(args)


if __name__ == '__main__':
    main()
