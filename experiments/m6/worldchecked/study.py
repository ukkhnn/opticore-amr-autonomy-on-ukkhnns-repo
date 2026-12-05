"""Bind the fifth study to registered geometry, existing candidate gates and goal-free physical validation."""
import json
from pathlib import Path

from replication import study as previous

PROTOCOL = Path(__file__).with_name('protocol.json')
PREREGISTERED = '994a3dcc7dcd198b8b708d8364fee2e259cc263a'
PASSAGE_SCRIPT = 'scripts/m6/verify_headon_passage.py'


def evidence_at(revision, gate, operations, policy, image):
    previous.require((gate,operations)==(policy['development_gate_path'],policy['operations_report_path']),
                     'not the registered candidate qualifications')
    pins = {**policy['registered_inputs'],policy['mission_manifest_path']:policy['mission_manifest_sha256'],
            'experiments/m6/comparison_scores.py':policy['scoring_sha256'],
            'experiments/m6/worldchecked/geometry.py':policy['generator_sha256'],
            'experiments/m6/gazebo-protocol.json':policy['original_protocol_sha256']}
    result = previous.evidence_at(revision,gate,operations,policy,image,
                                  protocol=PROTOCOL,registration=PREREGISTERED,pins=pins)
    previous.require(all(result[name]['autonomy_revision']==policy['frozen_candidate']
                         for name in ('development_gate','operations_report')), 'different qualified runtime')
    return result


def with_preflight(evidence, directory, policy, verify_raw):
    manifest = previous.ROOT/policy['mission_manifest_path']
    if verify_raw:
        from worldchecked.preflight import verify
        checksum = verify(directory, manifest, evidence['autonomy_revision'],evidence['docker_image_id'],evidence['upstream'])
    else:
        # Individual child trials must reproduce the plan bound by the fully audited phase controller.
        checksum = previous.digest(directory/'report.json')
    return {**evidence,'preflight_report':{'path':'preflight/report.json','sha256':checksum}}


def check_primary_closed(directory, evidence):
    if not (directory/'assessment.json').is_file():
        raise ValueError('reference requires the closed registered primary phase')
    plan = json.loads((directory/'plan.json').read_bytes())['plan']
    previous.require(plan['mode']=='primary' and plan['evidence']==evidence,
                     'reference gates or preflight differ from the closed primary')


def setup(args, policy):
    evidence,bundle = previous.setup(args,policy,operations=args.worldchecked_operations,resolver=evidence_at)
    evidence = with_preflight(evidence,args.out.parent/'preflight',policy,verify_raw=args.trial is None)
    if args.mode=='reference' and args.trial is None:
        check_primary_closed(args.out.parent/'primary',evidence)
    return evidence,bundle
