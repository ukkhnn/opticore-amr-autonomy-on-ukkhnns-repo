"""Reproduce the separately measured head-on trajectory evidence with native ROS deserialization."""
import csv
import json
import math

import numpy as np

import verify_headon_passage as geometry
from multiroute.design import passage_gate
from run_comparison import MEASURED, file_hash, read, seconds
from scene import MAP_IN_WORLD


def native_track(folder):
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(folder/'bag'), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    topic = '/amr1/ground_truth'
    if not any(t.name == topic and t.type == 'nav_msgs/msg/Odometry' for t in reader.get_all_topics_and_types()):
        raise ValueError(f'missing world odometry in {folder}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    positions = {}
    while reader.has_next():
        _, raw, _ = reader.read_next()
        msg = deserialize_message(raw, Odometry)
        if msg.header.frame_id.lstrip('/') != 'world':
            raise ValueError('wrong ground-truth frame')
        p = msg.pose.pose.position
        positions[seconds(msg.header.stamp)] = (p.x-MAP_IN_WORLD[0], p.y-MAP_IN_WORLD[1])
    return np.asarray(sorted((t,*p) for t,p in positions.items()))


def trajectory_metrics(folder, row):
    run = read(folder/'run.json')
    with (folder/'episodes.csv').open(newline='') as stream:
        episode, = csv.DictReader(stream)
    if (episode['run_id'] != row['run_id'] or run['run_id'] != row['run_id'] or run['id'] != row['mission']
            or episode['termination_reason'] != row['detail'] or episode['collision_known'] != '1'
            or episode['contact_source'] != 'gazebo_contacts'
            or (episode['collision'] == '1') != (row['outcome'] == 'collision')):
        raise ValueError('wrong registered physical trial or contact')
    begin, end = float(episode['started']), float(episode['ended'])
    poses = native_track(folder)
    if len(poses) < 2:
        raise geometry.IncompleteTrack('insufficient recorded ground truth')
    if not math.isclose(math.dist(geometry.positions(poses,[end])[0],run['goal']),row['physical_goal_error_m'],abs_tol=1e-5):
        raise ValueError('terminal pose does not match the audited score')
    with (folder/'actor.jsonl').open() as stream:
        observed = {run['goal_stamp']+e['elapsed']:e['world_xy'] for line in stream if (e:=json.loads(line))['action']=='observed'}
    if len(observed) < 2:
        raise geometry.IncompleteTrack('insufficient observed actor poses')
    actor = np.asarray(sorted((t,*p) for t,p in observed.items()),dtype=float)
    actor[:,1:] -= MAP_IN_WORLD[:2]
    hit = row['outcome']=='collision'
    values = geometry.measure_passage(poses,actor,run['start'],run['goal'],run['actor']['size'],begin,end,hit)
    if hit:
        if end-begin < .2:
            raise geometry.IncompleteTrack('insufficient movement history before contact')
        stamps=poses[:,0]
        recent=np.r_[end-.2,stamps[(stamps>end-.2)&(stamps<end)],end]
        speed=float(np.linalg.norm(np.diff(geometry.positions(poses,recent),axis=0),axis=1).sum()/.2)
        values.update(robot_speed_before_contact_mps=round(speed,5),stationary_contact=bool(speed<.03))
    return values


def verify(directory, passage_path, policy, mode):
    index = directory/'results.json'
    native, passage = read(index), read(passage_path)
    counts = passage_gate(native,passage,policy,mode,file_hash(index))
    rows = [r for r in native['rows'] if r['mission'] in policy['routes_by_family']['head_on']]
    identity = {'mission','arm','repeat','outcome','directory','run_id'}
    for row, reported in zip(rows,passage['trials']):
        expected = {}
        if row['outcome'] in MEASURED:
            try:
                expected = trajectory_metrics(directory/row['directory'],row)
            except geometry.IncompleteTrack as exc:
                expected = {'measurement_error': str(exc)}
        detail = {k:v for k,v in reported.items() if k not in identity}
        if detail != expected:
            raise ValueError(f'head-on passage does not reproduce from raw measurements: {row["mission"]}/{row["repeat"]}')
    return {'file': f'{mode}/passages.json', 'sha256':file_hash(passage_path), 'by_route':counts,
            'head_on_slots_verified': len(rows)}


def deployment(report, policy):
    main = report['primary']
    limits = policy['operations_headon_requirements']
    passed = main['native_decision'] == 'meets_preregistered_thresholds_on_this_warehouse'
    integrity = all(not report[m]['additional_integrity_findings'] for m in ('primary','reference'))
    criteria = {}
    for route in policy['routes_by_family']['head_on']:
        c = main['passages']['by_route'][route]['operational']
        criteria[route] = {'pass_and_arrive':c['pass_and_arrive'] >= limits['min_pass_and_arrive_each_route'],
                           'stationary_contact':c['stationary_contact'] <= limits['max_stationary_contacts'],
                           'measured':c['unmeasured'] <= limits['max_unmeasured']}
    eligible = passed and integrity and all(all(checks.values()) for checks in criteria.values())
    return {'decision':'adopt_on_registered_warehouse' if eligible else 'retain_b1',
            'statistical_criteria_passed':passed, 'raw_integrity_clear':integrity, 'criteria_by_head_on_route':criteria}
