"""Admit the fourth registered design and the identical physically qualified model and runtime."""
from pathlib import Path
from replication import study as previous

PROTOCOL = Path(__file__).with_name('protocol.json')
PREREGISTERED = 'f698e321a04bbb69a659157f8a12a91d350d2e9f'
PASSAGE_SOURCE = '39c0b954f6ba44ac61e5d78a626238db44a03697'
PASSAGE_SCRIPT = 'scripts/m6/verify_headon_passage.py'


def evidence_at(revision, gate_path, operations_path, policy, image):
    pins = {**policy['registered_inputs'], policy['mission_manifest_path']: policy['mission_manifest_sha256'],
            'experiments/m6/comparison_scores.py': policy['scoring_sha256'],
            'experiments/m6/multiroute/geometry.py': policy['generator_sha256'],
            'experiments/m6/gazebo-protocol.json': policy['original_protocol_sha256'],
            PASSAGE_SCRIPT: previous.hexdigest(previous.committed_file(PASSAGE_SOURCE, PASSAGE_SCRIPT))}
    return previous.evidence_at(revision, gate_path, operations_path, policy, image,
                                protocol=PROTOCOL, registration=PREREGISTERED, pins=pins)


def setup(args, policy):
    return previous.setup(args, policy, operations=args.multiroute_operations, resolver=evidence_at)
