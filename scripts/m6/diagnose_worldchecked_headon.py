"""Reconstruct the closed fifth study's 55 seed-7 head-on-2 encounters.

From the diagnosis checkout with rosbags 0.10.11 and NumPy installed:
PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner python scripts/m6/diagnose_worldchecked_headon.py --raw /path/to/worldchecked/primary --out NEW.json

All times are simulation seconds since run.json goal_stamp. Signed offsets are
relative to the current A* tangent. Counterfactual lane gaps concern the observed
actor only; no alternative robot trajectory is simulated.
"""
import argparse
import hashlib
from collections import Counter
from itertools import groupby
import json
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

import numpy as np
from rosbags.typesys import Stores, get_typestore

from amr_learned_planner.core import route_guidance
from amr_learned_planner.core.route_guidance import RouteGuidance, visible_passing_aim
from audit_hybrid_commands import signals
from replay_forklift_replan import ROOT, frames
from replay_headon_aisle import advance
from replay_localization import MAP_IN_WORLD
from replay_moving_pass import in_map, in_odom, rotation
from verify_headon_passage import digest, measure_row, positions, read

STUDY = '98b85a6cfbdc132067aff6a6f72bf26fa129cf0f'
CANDIDATE = '689d234228f4149276d3b4c783b11247c5c6b145'
MISSION = 'worldchecked-head_on-2'
SEALED = ROOT / 'experiments/m6/worldchecked-results/primary'


def sha_at(commit, path):
    relative = path.relative_to(ROOT)
    blob = subprocess.check_output(['git', 'show', f'{commit}:{relative}'], cwd=ROOT)
    return hashlib.sha256(blob).hexdigest()


def timeline(samples, key, start):
    return [[value, round(next(items)['stamp'] - start, 3)]
            for value, items in groupby(samples, key=lambda item: item[key])]


def read_acquisition(locals_, frame, actor, start):
    """Read the accepted branch's own fit and independently compare with Gazebo positions."""
    state = locals_['self']
    if state.track_id is None or state.aisle is not None or 'predicted' not in locals_:
        raise ValueError('unexpected acquisition branch in this fixed cohort')
    axis = locals_['axis']
    normal_map = rotation(frame.map_to_odom[2]) @ locals_['normal']
    origin = locals_['state'].projection
    origin_map = in_map(origin, frame)
    incumbent = float(locals_['incumbent'])
    times = np.asarray([t - start for t, _ in locals_['samples']])
    measured = positions(actor, times)
    centered = times - times.mean()
    actual_velocity = centered @ measured / (centered @ centered)
    future = times[-1] + locals_['encounter']
    future_gap = None
    if actor[0, 0] <= future <= actor[-1, 0]:
        xy = positions(actor, np.array([future]))[0]
        future_gap = abs(float((xy - origin_map) @ normal_map) - incumbent)
    lead = max(.65, min(1.05, .23 * locals_['along']))
    offsets = [state.offset, incumbent] if incumbent else [state.offset]
    visible = [visible_passing_aim(origin, axis, offset, lead, frame.robot, locals_['path'],
                                  locals_['state'], frame.points, frame.coverage) is not None
               for offset in offsets]
    return {
        'elapsed_s': round(frame.elapsed, 3), 'previous_offset_m': round(incumbent, 4),
        'selected_offset_m': round(state.offset, 4), 'selected_sweep_clear': visible[0],
        'previous_sweep_clear': visible[1] if incumbent else None,
        'sustained': bool(locals_['sustained']) if 'sustained' in locals_ else None,
        'threatens_previous': bool(locals_['threatens']) if 'threatens' in locals_ else None,
        'fit_span_s': round(float(np.ptp(times)), 4), 'forecast_horizon_s': round(float(locals_['encounter']), 4),
        'lidar_lateral_velocity_mps': round(float(locals_['lateral']), 5),
        'observed_lateral_velocity_mps': round(float(actual_velocity @ normal_map), 5),
        'predicted_actor_cross_m': round(float(locals_['predicted']), 5),
        'observed_future_gap_to_previous_lane_m': round(future_gap, 5) if future_gap is not None and incumbent else None,
    }


def replay(directory, run, elapsed):
    guide = RouteGuidance()
    acquisitions = []
    original = guide.oncoming.acquire
    goal_stamp = run['goal_stamp']
    samples = [item for line in (directory/'actor.jsonl').read_text().splitlines()
               if (item := json.loads(line))['action'] == 'observed']
    actor = np.array([(item['elapsed'], *item['world_xy']) for item in samples])
    actor[:, 1:] -= MAP_IN_WORLD[:2]

    def on_return(call, event, _):
        if event == 'return' and call.f_code is original.__code__ and guide.oncoming.track_id is not None:
            acquisitions.append(read_acquisition(call.f_locals, frame, actor, goal_stamp))

    def observe(*args, **kwargs):
        # Capture the frozen implementation's decision predicates, including
        # branches which were never evaluated. Do not replace its result.
        previous_profiler = sys.getprofile()
        sys.setprofile(on_return)
        try:
            return original(*args, **kwargs)
        finally:
            sys.setprofile(previous_profiler)

    previous = None
    ticks = mismatches = 0
    max_error = 0.
    yield_proposal = None
    original_sweep = route_guidance.observed_passage
    exit_checks = []
    def observe_sweep(*args, **kwargs):
        clear = original_sweep(*args, **kwargs)
        caller = sys._getframe(1)
        if (caller.f_code is visible_passing_aim.__code__
                and caller.f_back.f_code is type(guide.oncoming).target.__code__):
            exit_checks.append(bool(clear))
        return clear

    with patch.object(guide.oncoming, 'acquire', observe), patch.object(route_guidance, 'observed_passage', observe_sweep):
        for frame in frames(directory, run, 0., min(24., elapsed), include_retained=True,
                            raw_beams=True, include_warmup=True):
            if previous is None and guide.straight_corridor(frame.path, frame.goal):
                previous = in_map(frame.path, frame)
            exit_checks.clear()
            target = advance(guide, frame, in_odom(previous, frame) if previous is not None else None)
            if frame.elapsed < 13. or not frame.actor_target or target is None:
                continue
            ticks += 1
            mismatches += guide.mode != frame.recorded_mode
            max_error = max(max_error, float(np.max(np.abs(np.subtract(target, frame.measured_target)))))
            if frame.recorded_mode == 'YIELD' and yield_proposal is None:
                yield_proposal = {'actor': list(frame.actor_target), 'guidance': list(frame.measured_target),
                                  'chosen_exit_sweep_clear': exit_checks[-1] if exit_checks else None}
    return {'acquisitions': acquisitions, 'first_yield_proposal_v_w': yield_proposal,
            'ticks': ticks, 'mode_mismatches': mismatches, 'max_target_error_v_or_w': round(max_error, 6)}


def trial(directory, row, passage, manifest_sha, store):
    run = read(directory/'run.json')
    measured = measure_row(directory, row, manifest_sha, store)
    if any(passage.get(k) != v for k, v in measured.items()):
        raise ValueError('frozen physical passage differs from raw remeasurement')
    if run['autonomy_commit'] != run['comparison']['autonomy_revision'] or run['comparison']['seed'] != 7:
        raise ValueError('inconsistent recorded runtime or seed')
    start = run['goal_stamp']
    end = start + min(26., row['elapsed_s'])
    channels = signals(directory/'bag', row['bag_sha256'])
    def selected(name):
        rows = (item for item in channels[name] if start <= item['stamp'] <= end)
        return sorted(rows, key=lambda item: item['stamp'])
    health = selected('learned_planner/health')
    arbiter = selected('cmd_arbiter/state')
    last_moving = max(item['stamp'] - start for item in arbiter if abs(item['command'][0]) > .02)
    return {'directory': row['directory'], 'run_id': row['run_id'], 'repeat': row['repeat'],
            'outcome': row['outcome'], 'elapsed_s': round(row['elapsed_s'], 3),
            'moving_pass': measured['moving_lateral_pass'], 'stationary_contact': measured.get('stationary_contact', False),
            'terminal_speed_mps': measured.get('robot_speed_before_contact_mps'),
            'navigation': timeline(health, 'navigation_mode', start),
            'shield_stop_s': next((round(h['stamp']-start, 3) for h in health if h['shield_mode']=='STOP'), None),
            'arbiter': timeline(arbiter, 'state', start),
            'last_forward_command_s_before_contact': round(last_moving, 3) if row['outcome']=='collision' else None,
            # Other raw hashes are committed in the index under this run ID.
            'replay_sha256': digest(directory/'replay.jsonl'), 'episodes_sha256': digest(directory/'episodes.csv'),
            'replay': replay(directory, run, row['elapsed_s'])}


def bounds(values):
    return [round(min(values), 5), round(max(values), 5)] if values else None


def summarize(rows):
    acquisitions = [a for r in rows for a in r['replay']['acquisitions']]
    switches = [a for a in acquisitions if a['previous_offset_m'] * a['selected_offset_m'] < 0.]
    forecast_gaps = [a['observed_future_gap_to_previous_lane_m'] for a in switches
                     if a['observed_future_gap_to_previous_lane_m'] is not None]
    yield_rows = [r for r in rows if r['replay']['first_yield_proposal_v_w'] is not None]
    return {'count': len(rows), 'moving_pass_and_arrive': sum(r['moving_pass'] and r['outcome']=='success' for r in rows),
            'stationary_contact': sum(r['stationary_contact'] for r in rows),
            'mode_sequences': dict(Counter(' '.join(v for v, _ in r['navigation']) for r in rows)),
            'oncoming_acquisitions': len(acquisitions), 'opposite_side_switches': len(switches),
            'switches_with_both_sweeps_clear': sum(a['previous_sweep_clear'] and a['selected_sweep_clear'] for a in switches),
            'switches_with_previous_lane_threat': sum(a['threatens_previous'] is True for a in switches),
            'switch_elapsed_s_min_max': bounds([a['elapsed_s'] for a in switches]),
            'future_gap_observed_switches': len(forecast_gaps), 'observed_future_gap_m_min_max': bounds(forecast_gaps),
            'first_yield_rejected_chosen_exit': sum(r['replay']['first_yield_proposal_v_w']['chosen_exit_sweep_clear'] is False for r in yield_rows),
            'positive_seed_speed_at_first_yield': sum(r['replay']['first_yield_proposal_v_w']['actor'][0] > 0. for r in yield_rows),
            'stationary_command_to_collision_s_min_max': bounds([r['elapsed_s']-r['last_forward_command_s_before_contact'] for r in rows if r['stationary_contact']]),
            'shield_stops': sum(r['shield_stop_s'] is not None for r in rows),
            'replayed_ticks': sum(r['replay']['ticks'] for r in rows),
            'replay_mode_mismatches': sum(r['replay']['mode_mismatches'] for r in rows),
            'max_target_error_v_or_w': max(r['replay']['max_target_error_v_or_w'] for r in rows)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--raw', type=Path, required=True, help='closed primary acquisition directory')
    parser.add_argument('--out', type=Path, required=True, help='unused output path')
    args = parser.parse_args()
    hashes = {name: sha_at(STUDY, SEALED/name) for name in ('results.json', 'passages.json')}
    if any(digest(SEALED/name) != sha for name, sha in hashes.items()) or digest(args.raw/'results.json') != hashes['results.json']:
        raise ValueError('primary source differs from the sealed release')
    index = read(SEALED/'results.json')
    evidence = index['plan']['evidence']
    protected = ['integrations/ros2/amr_learned_planner', 'packages/amr_lite']
    subprocess.run(['git', 'diff', '--quiet', CANDIDATE, '--', *protected], cwd=ROOT, check=True)
    bundle = ROOT/'experiments/m6/models/return-bc-passing-v2/7/bundle'
    if evidence['seed'] != 7 or any(digest(bundle/k) != sha for k, sha in evidence['hashes'].items()):
        raise ValueError('seed or bundle differs from the sealed study')
    physical = read(SEALED/'passages.json')
    by_dir = {r['directory']: r for r in physical['trials']}
    store = get_typestore(Stores.ROS2_HUMBLE)
    rows = [trial(args.raw/r['directory'], r, by_dir[r['directory']], physical['manifest_sha256_by_mission'][MISSION], store)
            for r in index['rows'] if r['mission']==MISSION and r['arm']=='operational']
    if len(rows)!=55 or len({r['run_id'] for r in rows})!=55:
        raise ValueError('expected 55 distinct physical attempts')
    summary = {outcome: summarize([r for r in rows if r['outcome']==outcome]) for outcome in ('collision', 'success')}
    source_files = [ROOT/'scripts/m6'/name for name in (
        'replay_forklift_replan.py', 'replay_headon_aisle.py', 'replay_moving_pass.py', 'audit_hybrid_commands.py',
        'verify_headon_passage.py', 'diagnose_confirmation_motion.py')]
    source_files += [ROOT/'scripts/m5/replay_localization.py', Path(route_guidance.__file__),
                     Path(route_guidance.__file__).with_name('scan_detour.py')]
    helper_hashes = {str(path.relative_to(ROOT)): digest(path) for path in source_files}
    if any(digest(path) != sha_at(STUDY, path) for path in source_files):
        raise ValueError('analysis helper or guidance changed since the sealed source')
    result = {'scope': 'Post-hoc fixed-input diagnosis of the closed fifth study. No additional trials.',
              'sealed_revision': STUDY, 'candidate_revision': CANDIDATE, 'acquisition_revision': evidence['autonomy_revision'],
              'source_sha256': helper_hashes, 'mission': MISSION, 'arm': 'operational', 'seed': 7, 'bundle_sha256': evidence['hashes'],
              'published_primary_sha256': hashes, 'protected_source_directories': protected,
              'clock': 'Simulation seconds after run.json goal_stamp. Recorded modes cover the encounter through min(26 s, termination); replay error covers 13 to min(24 s, termination).',
              'summary': summary, 'trials': rows}
    with args.out.open('x') as output:
        # Keep each trial on one line so repeats can be diffed individually.
        header = json.dumps({k:v for k,v in result.items() if k!='trials'}, indent=2)
        output.write(header[:-2] + ',\n  "trials": [\n    ' + ',\n    '.join(json.dumps(r) for r in rows) + '\n  ]\n}\n')


if __name__ == '__main__':
    main()
