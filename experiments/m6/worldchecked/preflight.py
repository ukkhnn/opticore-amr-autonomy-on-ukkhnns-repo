"""Observe all eight registered Gazebo starts without creating a goal publisher."""
from __future__ import annotations

import argparse
from bisect import bisect_left
from contextlib import ExitStack, closing
from functools import partial
import json
import math
import os
from pathlib import Path
import re
import shutil
import sqlite3
import subprocess
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'experiments/m2'))
from mission_spec import MAP, digest
from run_mission import child, seconds
from scene import world_xy
try:
    from .world import INPUTS as COLLISION_FILES
except ImportError:  # Executable entry point in the isolated native checkout.
    from world import INPUTS as COLLISION_FILES

IMAGE = 'sha256:80c1de731d0aa032aec28e2ab6d49a819326ae1a5aec6557f250c356f67f388b'
UPSTREAM = 'e8c9197ac2801c2770c83a7ee696b2b992d473b8'
GOAL = '/amr1/goal_pose'
CONTACT = '/amr1/m2/contacts'
TRUTH = '/amr1/ground_truth'
SCAN = '/amr1/lidar'
TOPICS = {GOAL: 'geometry_msgs/msg/PoseStamped', CONTACT: 'std_msgs/msg/String',
          TRUTH: 'nav_msgs/msg/Odometry', SCAN: 'sensor_msgs/msg/LaserScan',
          '/clock': 'rosgraph_msgs/msg/Clock', '/tf': 'tf2_msgs/msg/TFMessage'}
LINKS = (('map', 'amr1/odom_filtered'), ('amr1/odom_filtered', 'amr1/base_footprint'))
TESTS = ('m2_physics_contact_samples', 'm2_fortress_contact_calibration')
WINDOW = 3.0


def read(path):
    return json.loads(path.read_bytes())


def save(path, obj):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(obj, indent=2, allow_nan=False) + '\n')
    tmp.replace(path)


def starts(manifest):
    data = read(manifest)
    if data['frame'] != 'map' or data['start_yaw_rad'] != 0 or data['map_sha256'] != digest(MAP):
        raise ValueError('unexpected registered start frame, initial yaw or map')
    points = [tuple(data['stations'][m['from']]) for m in data['missions']]
    if (len(points) != 8 or len(set(points)) != 8 or
            any(len(x) != 2 or not all(map(math.isfinite, x)) for x in points)):
        raise ValueError('expected eight distinct finite registered starts')
    return points


def provenance(path, manifest, revision, image, upstream):
    if not re.fullmatch(r'[0-9a-f]{40}', revision) or image != IMAGE or upstream != UPSTREAM:
        raise ValueError('source, container or upstream pin mismatch')
    for name, expected in [('autonomy.sha', revision), ('upstream.sha', upstream), ('docker-image-id', image)]:
        if (path / name).read_text().strip() != expected:
            raise ValueError('environment pin mismatch: ' + name)
    registered_manifest = subprocess.check_output(['git', 'show', revision + ':experiments/m6/worldchecked/missions.json'], cwd=ROOT)
    if registered_manifest != manifest.read_bytes():
        raise ValueError('manifest differs from the pinned acquisition revision')
    registered = read(path / 'registered-contact-tests.json')['tests']
    tests = {entry['name'] for entry in registered}
    calibration = (path / 'contact-calibration.log').read_text()
    if (not set(TESTS) <= tests or '100% tests passed, 0 tests failed out of 2' not in calibration or
            any(not re.search(r'Test\s+#\d+:\s+' + test + r'\s+\.+\s+Passed\b', calibration) for test in TESTS)):
        raise ValueError('missing native contact calibration')
    return {'autonomy_revision': revision, 'docker_image_id': image, 'upstream': upstream,
            'environment_sha256': {name: digest(path / name) for name in (
                'autonomy.sha', 'upstream.sha', 'docker-image-id', 'registered-contact-tests.json', 'contact-calibration.log')},
            'manifest_sha256': digest(manifest), 'map_sha256': digest(MAP),
            'contact_calibration_sha256': digest(path / 'contact-calibration.log'),
            'registered_contact_tests_sha256': digest(path / 'registered-contact-tests.json')}


def decoder():
    try:
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError:
        from rosbags.typesys import Stores, get_typestore
        return get_typestore(Stores.ROS2_HUMBLE).deserialize_cdr
    message_types = {kind: get_message(kind) for kind in TOPICS.values()}
    return lambda raw, kind: deserialize_message(raw, message_types[kind])


def pose(xyz, q):
    if (not all(map(math.isfinite, (xyz.x, xyz.y, q.x, q.y, q.z, q.w))) or
            abs(math.hypot(q.x, q.y, q.z, q.w) - 1.) > .001):
        raise ValueError('invalid pose')
    return (float(xyz.x), float(xyz.y), math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z)))


def compose_xy(first, second):
    x, y, angle = first
    along, cross, _ = second
    return (x + math.cos(angle)*along - math.sin(angle)*cross,
            y + math.sin(angle)*along + math.cos(angle)*cross)


def window(series, start, end, maximum_gap=.5):
    times = sorted(series)
    if len(times) < 2 or times[0] > start + .001 or times[-1] < end - .001:
        raise ValueError('incomplete sensor coverage')
    lo = max(0, bisect_left(times, start) - 1)
    hi = min(len(times), bisect_left(times, end) + 1)
    stamps = times[lo:hi]
    if any(b - a > maximum_gap for a, b in zip(stamps, stamps[1:])):
        raise ValueError('sensor gap in readiness window')
    return stamps


def measure(folder, xy, decode):
    import yaml
    bag = folder / 'bag'
    info = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    parts = info['relative_file_paths']
    if len(parts) != 1 or Path(parts[0]).name != parts[0] or not parts[0].endswith('.db3'):
        raise ValueError('expected one native SQLite bag')
    counts = {r['topic_metadata']['name']: r['message_count'] for r in info['topics_with_message_count']}
    data = {name: {} for name in (TRUTH, CONTACT, SCAN, '/clock', *LINKS)}
    goals = 0
    touched = set()
    collisions = 0
    db = bag / parts[0]
    if not db.is_file() or any(Path(str(db) + s).exists() for s in ('-shm', '-wal', '-journal')):
        raise ValueError('missing or unsealed native SQLite bag')
    with closing(sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1', uri=True)) as conn:
        if conn.execute('PRAGMA quick_check').fetchone() != ('ok',):
            raise ValueError('damaged native SQLite bag')
        table = dict(conn.execute('SELECT name,type FROM topics'))
        if table != TOPICS:
            raise ValueError('native bag topics differ from registered observations')
        actual = dict(conn.execute('SELECT t.name,count(m.id) FROM topics t LEFT JOIN messages m ON m.topic_id=t.id GROUP BY t.id'))
        if actual != counts:
            raise ValueError('native bag metadata disagrees with SQLite')
        for name, raw in conn.execute('SELECT t.name,m.data FROM messages m JOIN topics t ON t.id=m.topic_id ORDER BY m.id'):
            msg = decode(raw, TOPICS[name])
            if name == GOAL:
                goals += 1
            elif name == CONTACT:
                item = json.loads(msg.data)
                if (item.get('source') != 'gazebo_contacts' or type(item.get('collision')) is not bool or
                        not isinstance(item.get('pairs'), list) or type(item.get('collision_events')) is not int or
                        type(item.get('coverage_epoch')) is not int or not math.isfinite(item['stamp'])):
                    raise ValueError('invalid calibrated physical contact sample')
                collisions += int(bool(item['collision'] or item['pairs'] or item['collision_events']))
                touched.update(str(entity) for pair in item['pairs'] for entity in pair if entity != 'amr1')
                data[CONTACT][float(item['stamp'])] = item['coverage_epoch']
            elif name == TRUTH:
                if msg.header.frame_id.lstrip('/') != 'world':
                    raise ValueError('unexpected ground-truth frame')
                p = msg.pose.pose
                data[TRUTH][seconds(msg.header.stamp)] = pose(p.position, p.orientation)
            elif name == SCAN:
                if (msg.header.frame_id.lstrip('/') in ('amr1/lidar_link', 'amr1/base_footprint/lidar_sensor') and
                        any(math.isfinite(v) and msg.range_min <= v <= msg.range_max for v in msg.ranges)):
                    data[SCAN][seconds(msg.header.stamp)] = True
            elif name == '/clock':
                data[name][seconds(msg.clock)] = True
            elif name == '/tf':
                for tr in msg.transforms:
                    link = (tr.header.frame_id.lstrip('/'), tr.child_frame_id.lstrip('/'))
                    if link in LINKS:
                        data[link][seconds(tr.header.stamp)] = pose(tr.transform.translation, tr.transform.rotation)
    raw_hashes = {p.name: digest(p) for p in (bag/'metadata.yaml', db)}
    row = {'goal_count': goals, 'contact_samples_with_collision_history': collisions,
           'contact_models': sorted(touched), 'topic_counts': actual, 'bag_sha256': raw_hashes}
    try:
        if any(not records for records in data.values()):
            raise ValueError('required sensor or transform absent')
        end = min(max(s) for s in data.values())
        begin = end - WINDOW
        stamps = {k: window(series, begin, end) for k, series in data.items()}
        gt = [data[TRUTH][s] for s in stamps[TRUTH]]
        world = world_xy(xy)
        error = max(math.dist(p[:2], world) for p in gt)
        yaw_error = max(abs(p[2]) for p in gt)
        offsets = []
        for s in stamps[LINKS[0]]:
            first = data[LINKS[0]][s]
            times = stamps[LINKS[1]]
            nearest = min(times, key=lambda t: abs(t-s))
            offsets.append(math.dist(compose_xy(first, data[LINKS[1]][nearest]), xy))
        epochs = {data[CONTACT][s] for s in stamps[CONTACT]}
        n_contacts = len(stamps[CONTACT])
        row.update(window_sim_s=[round(begin, 9), round(end, 9)], contact_samples_in_window=n_contacts,
                   truth_samples_in_window=len(gt), max_world_error_m=round(error, 9),
                   max_initial_yaw_error_rad=round(yaw_error, 9), max_map_error_m=round(max(offsets), 9),
                   contact_coverage_epochs=sorted(epochs))
        if (goals or collisions or touched or len(epochs) != 1 or n_contacts < 12 or
                error > .20 or yaw_error > .12 or max(offsets) > .50):
            raise ValueError('goal-free clear settled spawn criteria failed')
        row['clear'] = True
    except ValueError as exc:
        row.update(clear=False, reason=str(exc))
    return row

# SHA256 of the warehouse files in the pinned M2 upstream pilot archive.
WAREHOUSE = {
    'maps/warehouse_map.pgm': '9c05eb3ca202e7d370830ef1abf9c86a8757a12e4606bb4b3096a289d5ddc7ea',
    'maps/warehouse_map.yaml': '6c8c41a2579f6c84284d5556d6ff1ff195cfd97e81a02f55b2ff67667682c363',
    **COLLISION_FILES,
}


def capture(folder, xy):
    """One fresh ROS domain/partition. Every endpoint of the observer is a subscription."""
    os.environ.update(ROS_DOMAIN_ID='91', ROS_LOCALHOST_ONLY='1', IGN_PARTITION='wc_'+uuid.uuid4().hex)
    import rclpy
    import rosbag2_py
    from ament_index_python.packages import get_package_share_directory
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    installed = Path(get_package_share_directory('amr_bringup'))
    resource_root = Path(os.environ['IGN_GAZEBO_RESOURCE_PATH'].split(os.pathsep)[0])
    fingerprint = {name: digest(resource_root/name.removeprefix('models/') if name.startswith('models/')
                                else installed/name) for name in WAREHOUSE}
    if fingerprint != WAREHOUSE:
        raise ValueError('installed models or world differ from upstream archive')
    folder = folder.resolve()
    save(folder/'installed.json', fingerprint)
    x, y = world_xy(xy)
    policy = read(Path(__file__).with_name('protocol.json'))
    bundle = ROOT / 'experiments/m6/models/return-bc-passing-v2/7/bundle'
    command = ['ros2','launch','amr_learned_planner','m2_baseline.launch.py', 'planner:=b1', 'robot:=amr1',
               'models_dir:='+str(resource_root), 'spawn_x:='+str(x), 'spawn_y:='+str(y), policy['localization'], policy['navigation_tuning'],
               *policy['candidate_launch'], 'm3_bundle:='+str(bundle), 'm3_trace:='+str(folder/'replay.jsonl')]
    with ExitStack() as stack:
        rclpy.init(args=[])
        stack.callback(rclpy.shutdown)
        node = Node('worldchecked_passive_observer', start_parameter_services=False)
        stack.callback(node.destroy_node)
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(folder/'bag'),storage_id='sqlite3'),
                    rosbag2_py.ConverterOptions('', ''))
        latest = {}
        transforms = {}
        classes = {name:get_message(kind) for name,kind in TOPICS.items()}
        def received(topic, payload):
            writer.write(topic, payload, time.time_ns())
            if topic == GOAL:
                return
            msg = deserialize_message(payload, classes[topic])
            if topic == '/clock':
                latest['/clock'] = seconds(msg.clock)
            elif topic == CONTACT:
                latest[CONTACT] = float(json.loads(msg.data)['stamp'])
            elif topic in (TRUTH, SCAN):
                latest[topic] = seconds(msg.header.stamp)
            elif topic == '/tf':
                for tr in msg.transforms:
                    link = (tr.header.frame_id.lstrip('/'), tr.child_frame_id.lstrip('/'))
                    if link in LINKS:
                        latest[link] = seconds(tr.header.stamp)
                        transforms[link] = pose(tr.transform.translation, tr.transform.rotation)
        # Explicit topic registration preserves the zero count for a goal topic with no publisher.
        for name, kind in TOPICS.items():
            writer.create_topic(rosbag2_py.TopicMetadata(name=name, type=kind, serialization_format='cdr'))
            node.create_subscription(classes[name], name, partial(received, name),
                                     qos_profile_sensor_data, raw=True)
        until = time.monotonic() + 1.2
        while time.monotonic() < until:
            rclpy.spin_once(node,timeout_sec=.05)
        if any(ns == '/amr1' for _,ns in node.get_node_names_and_namespaces()):
            raise RuntimeError('readiness domain already occupied')
        anchors = (TRUTH, CONTACT, SCAN, '/clock', *LINKS)
        with child(command, folder/'launch.log') as launch:
            first = None
            ready_since = None
            limit = time.monotonic() + 120.
            while time.monotonic() < limit:
                if launch.poll() is not None:
                    raise RuntimeError('warehouse exited during readiness observation')
                # Drain a high-rate /clock without delaying low-rate physical sensors.
                rclpy.spin_once(node, timeout_sec=.05)
                if all(key in latest for key in anchors):
                    watermark = min(latest[key] for key in anchors)
                    if first is None:
                        first = watermark
                    p = compose_xy(transforms[LINKS[0]], transforms[LINKS[1]])
                    if math.dist(p, xy) <= .50:
                        if ready_since is None:
                            ready_since = watermark
                    else:
                        ready_since = None
                    if ((ready_since is not None and watermark >= ready_since + WINDOW + 2.) or
                            watermark >= first + 35.):
                        break
            else:
                raise RuntimeError('wall deadline waiting for the physical readiness window')
        del writer  # Humble SequentialWriter closes and writes metadata on destruction.


def report(path, manifest, revision, image, upstream):
    env = provenance(path, manifest, revision, image, upstream)
    points = starts(manifest)
    decode = decoder()
    rows = []
    expected = {f'start-{index+1:02d}' for index in range(len(points))}
    if {p.name for p in path.glob('start-*')} != expected:
        raise ValueError('missing or extra registered observation directory')
    for index, xy in enumerate(points):
        folder = path / f'start-{index+1:02d}'
        row = {'start_index':index, 'map_xy':list(xy), 'world_xy':list(world_xy(xy)), 'start_yaw_rad':0.}
        try:
            details = measure(folder, xy, decode)
            row.update(details)
            capture_status = read(folder/'capture.json')
            if capture_status != {'exit_code':0} or read(folder/'installed.json') != WAREHOUSE:
                raise ValueError('native process, models or world did not match the registered observation')
        except (OSError, ValueError, KeyError, sqlite3.DatabaseError) as exc:
            row.update(clear=False, reason=str(exc))
        if 'bag_sha256' not in row:
            row['bag_sha256'] = {f.name: digest(f) for f in sorted((folder/'bag').glob('*')) if f.is_file()}
        for name in ('installed.json', 'capture.json'):
            if (folder/name).is_file():
                row[name.removesuffix('.json')+'_sha256'] = digest(folder/name)
        rows.append(row)
    return {**env, 'scope':'registered no-goal spawn readiness', 'verdict':'passed' if all(x.get('clear') for x in rows) else 'failed',
            'world_model_sha256':WAREHOUSE, 'observations':rows}


def verify(path, manifest, revision, image, upstream):
    """Recompute the report from eight sealed bags and the pinned native calibration."""
    path, manifest = Path(path), Path(manifest)
    result = report(path, manifest, revision, image, upstream)
    if result != read(path/'report.json') or result['verdict'] != 'passed':
        raise ValueError('registered spawn readiness did not pass raw verification')
    return digest(path/'report.json')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, required=True)
    action=parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--out', type=Path)
    action.add_argument('--verify', type=Path)
    parser.add_argument('--environment', type=Path, default=Path('/results/trials'))
    parser.add_argument('--revision', help='expected acquisition revision for standalone raw verification')
    parser.add_argument('--capture-index', type=int, choices=range(8), help=argparse.SUPPRESS)
    args=parser.parse_args()
    points=starts(args.manifest)
    if args.capture_index is not None:
        if args.out is None:
            parser.error('capture requires an output directory')
        capture(args.out, points[args.capture_index])
        return
    if args.verify:
        revision=args.revision or subprocess.check_output(['git','rev-parse','HEAD'], cwd=ROOT, text=True).strip()
        print(verify(args.verify, args.manifest, revision, IMAGE, UPSTREAM))
        return
    out=args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    for name in ('autonomy.sha','upstream.sha','registered-contact-tests.json','contact-calibration.log'):
        shutil.copyfile(args.environment/name, out/name)
    shutil.copyfile(args.environment.parent/'docker-image-id', out/'docker-image-id')
    revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    provenance(out,args.manifest,revision,IMAGE,UPSTREAM)
    for index in range(len(points)):
        folder = out / f'start-{index+1:02d}'
        folder.mkdir()
        command=[sys.executable,str(Path(__file__).resolve()),'--manifest',str(args.manifest.resolve()),
                 '--out',str(folder),'--capture-index',str(index)]
        with (folder/'capture.log').open('x') as stream:
            proc=subprocess.run(command,stdout=stream,stderr=subprocess.STDOUT)
        save(folder/'capture.json',{'exit_code':proc.returncode})
        print(f'Readiness {index+1}/8 sealed',flush=True)
    result=report(out,args.manifest,revision,IMAGE,UPSTREAM)
    save(out/'report.json',result)
    print('Registered readiness '+result['verdict'],flush=True)
    if result['verdict']!='passed':
        raise SystemExit(1)


if __name__ == '__main__':
    main()
