"""Admit a qualified post-confirmation candidate using objects reachable from the new release."""
import ast
import hashlib
import json
from pathlib import Path
import subprocess

from candidate_set import CandidateSet, candidate_identity, committed_file
from confirmation_study import SHA256, validate_gate
from mission_spec import digest

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
PROTOCOL = HERE / 'protocol.json'
PREREGISTERED = '1d055828ccc45d9d6984e35300d97793844a29df'
BUNDLE = Path('experiments/m6/models/return-bc-passing-v2/7/bundle')


def require(condition, message):
    if not condition:
        raise ValueError(message)


def hexdigest(data):
    return hashlib.sha256(data).hexdigest()


def inherited_model(policy):
    # Squash releases retain the published pool, selection, deployed bytes and previous raw-data
    # verification. A HEAD-only bundle need not contain the pre-squash acquisition Git objects.
    prior = policy['previous_release_revision']
    previous_raw = committed_file(prior, 'experiments/m6/confirmation-results/verification.json')
    require(hexdigest(previous_raw) == policy['previous_confirmation_verification_sha256'], 'changed prior release evidence')
    previous = json.loads(previous_raw)['evidence']
    ready = json.loads(committed_file(prior, 'experiments/m6/return-readiness.json'))
    require(all(ready[k] == previous[k] for k in ('seed', 'hashes', 'docker_image_id', 'upstream', 'model_source'))
            and ready['seed'] == 7, 'original selection and audited deployment disagree')
    source = ready['model_source']
    selection_raw = committed_file(prior, source['path'])
    require(hexdigest(selection_raw) == source['sha256'], 'wrong selected report')
    report = json.loads(selection_raw)
    pool_raw = committed_file(prior, Path(source['path']).with_name(report['pool_file']))
    require(hexdigest(pool_raw) == source['pool_sha256'] == report['pool_sha256']
            and json.loads(pool_raw) == report['pool'] and source['selected_seed'] == report['selected_seed'] == 7,
            'changed candidate pool or selection')
    require(all(report['pool']['models']['7'][name] == sha == hexdigest(committed_file(prior, BUNDLE/name))
                for name, sha in ready['hashes'].items()), 'wrong previously deployed model')
    training = source['training_source']
    require(hexdigest(committed_file(prior, training['path'])) == training['sha256'], 'wrong model training source')
    return ready, CandidateSet({'7': ready['hashes']}, source)


def check_candidate(revision, acquisition):
    # Compare the running robot and physical evidence pipeline. Study-only schedule dispatch,
    # publication and extra development scenario registration do not drive the robot.
    subprocess.run(['git', '-C', str(ROOT), 'merge-base', '--is-ancestor', revision, acquisition], check=True)
    subprocess.run(['git', '-C', str(ROOT), 'diff', '--quiet', revision, acquisition, '--',
                    'integrations/ros2', 'packages/amr_lite', 'experiments/m6/models',
                    'experiments/m2/mission_spec.py', 'experiments/m2/missions.json', 'experiments/m2/scene.py',
                    'experiments/m2/run_mission.py', 'scripts/m2/summarize_baseline.py',
                    'experiments/m5/candidate_set.py', 'experiments/m6/gazebo-protocol.json'], check=True)
    shared = {'acquire_one', 'resolve_case', 'score', 'physical_evidence', 'check_span', 'file_hash', 'read'}
    def physical_functions(commit):
        tree = ast.parse(committed_file(commit, 'experiments/m6/run_comparison.py'))
        return {fn.name: ast.dump(fn) for fn in tree.body if isinstance(fn, ast.FunctionDef) and fn.name in shared}
    baseline = physical_functions(revision)
    require(baseline.keys() == shared and baseline == physical_functions(acquisition), 'changed shared physical scoring or driver')


def operations_gate(report, gate_identity, model, policy, image):
    require(report['scope'] == 'M6 follow-up seed 7 M5 operational verification'
            and report['verdict'] == report['native_verdict'] == 'passed' and report['native_exit'] == 'complete 0'
            and report['development_gate'] == gate_identity and report['candidate_launch'] == policy['candidate_launch']
            and report['seed'] == 7 and report['bundle_hashes'] == model.models['7']
            and report['selection'] == model.evidence and report['docker_image_id'] == image
            and report['upstream'] == policy['upstream_revision'], 'M5 report does not verify the same development candidate')
    cases = ['baseline', 'blockage', 'sequence', 'faults', 'transport', 'pair', 'fleet']
    require([r['case'] for r in report['trials']] == cases, 'missing or duplicated M5 condition')
    for row in report['trials']:
        dual = row['case'] in ('pair', 'fleet')
        hashes = model.models['7']
        require(row['seed'] == 7 and row['outcome'] == 'passed'
                and row['bundle_sha256'] == (hashes['bundle.json'] if dual else hashes)
                and SHA256.fullmatch(row['raw_sha256']['run.json'])
                and set(row['active_health_modes']) == ({'amr1', 'amr2'} if dual else {'amr1'}),
                'M5 trial lacks active candidate evidence')


def evidence_at(revision, gate_path, operations_path, policy, image, *, protocol=PROTOCOL, registration=PREREGISTERED, pins=None):
    subprocess.run(['git', '-C', str(ROOT), 'merge-base', '--is-ancestor', registration, revision], check=True)
    protocol_raw = committed_file(registration, protocol.relative_to(ROOT))
    require(policy == json.loads(protocol_raw), 'policy differs from preregistration')
    require(protocol.read_bytes() == protocol_raw == committed_file(revision, protocol.relative_to(ROOT)), 'changed registered protocol')
    pinned = {'experiments/m6/replication/missions.json': 'mission_manifest_sha256',
              'experiments/m6/replication/generate_missions.py': 'generator_sha256',
              'experiments/m6/replication/schedule.py': 'schedule_code_sha256',
              'experiments/m6/replication/scores.py': 'replication_scoring_sha256',
              'experiments/m6/comparison_scores.py': 'scoring_sha256',
              'experiments/m6/gazebo-protocol.json': 'original_protocol_sha256',
              'experiments/m2/missions.json': 'original_manifest_sha256',
              'experiments/m6/confirmation/missions.json': 'previous_confirmation_manifest_sha256'}
    if pins is None:
        pins = {path: policy[key] for path, key in pinned.items()}
    for path, expected in pins.items():
        require(digest(ROOT/path) == expected == hexdigest(committed_file(revision, path)), 'changed registered input: '+path)
    ready, model = inherited_model(policy)
    require(ready['docker_image_id'] == image and ready['upstream'] == policy['upstream_revision'], 'wrong pinned image or upstream')
    seed, hashes = candidate_identity(ROOT/BUNDLE, model)
    require(all(hexdigest(committed_file(revision, BUNDLE/name)) == h for name,h in hashes.items()), 'staged weights differ')
    gate_raw = committed_file(revision, gate_path)
    gate = json.loads(gate_raw)
    validate_gate(gate, policy, hashes, image)
    gate_id = {'path': gate_path, 'sha256': hexdigest(gate_raw), 'autonomy_revision': gate['autonomy_revision']}
    ops_raw = committed_file(revision, operations_path)
    ops = json.loads(ops_raw)
    operations_gate(ops, gate_id, model, policy, image)
    for source in {gate['autonomy_revision'], ops['autonomy_revision']}:
        check_candidate(source, revision)
    return {'autonomy_revision': revision, 'preregistered_revision': registration,
            'docker_image_id': image, 'upstream': policy['upstream_revision'], 'seed':seed,
            'hashes':hashes, 'model_source':model.evidence, 'protocol_sha256':hexdigest(protocol_raw),
            'mission_manifest_sha256':policy['mission_manifest_sha256'], 'schedule_sha256':policy['schedule_sha256'],
            'candidate_launch':policy['candidate_launch'], 'persistent_actor':policy['persistent_actor'],
            'development_gate':gate_id, 'operations_report':{'path':operations_path,'sha256':hexdigest(ops_raw),
                                                            'autonomy_revision':ops['autonomy_revision']}}


def setup(args, policy, *, operations=None, resolver=evidence_at):
    revision = subprocess.check_output(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'],text=True).strip()
    env = args.environment
    require((env/'autonomy.sha').read_text().strip() == revision
            and (env/'upstream.sha').read_text().strip() == policy['upstream_revision']
            and '100% tests passed, 0 tests failed out of 2' in (env/'contact-calibration.log').read_text(),
            'physical calibration or acquisition source mismatch')
    image = (env.parent/'docker-image-id').read_text().strip()
    operations = operations or args.replication_operations
    evidence = resolver(revision, args.confirmation_gate, operations, policy, image)
    return evidence, ROOT/BUNDLE
