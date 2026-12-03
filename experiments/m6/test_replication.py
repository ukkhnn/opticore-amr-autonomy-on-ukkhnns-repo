"""Verify the new schedule, exact old-study equivalence and source admission without physics."""
from collections import Counter
from copy import deepcopy
import hashlib
import json
import math

import pytest
import run_comparison as runner
from replication import study
from replication.generate_missions import generate
from replication.power import static_power
from replication.scores import summarize


def test_geometry_is_first_deterministic_draw_and_disjoint():
    policy = runner.read(study.PROTOCOL)
    fresh = runner.load_cases(runner.ROOT / policy['mission_manifest_path'])
    assert fresh == generate()
    prior = (runner.load_cases(), runner.load_cases(runner.ROOT / 'experiments/m6/confirmation/missions.json'))
    for case in fresh['missions']:
        start, goal = [fresh['stations'][case[k]] for k in ('from','to')]
        for spec in prior:
            assert min(math.dist(p, q) for p in (start,goal) for q in spec['stations'].values()) >= 1
            assert all({tuple(start),tuple(goal)} != {tuple(spec['stations'][old[k]]) for k in ('from','to')}
                       for old in spec['missions'])


def test_frozen_schedule_keeps_adjacent_pairs_and_balances_order():
    policy = runner.read(study.PROTOCOL)
    schedule = runner.jobs('primary', policy)
    reference = runner.jobs('reference', policy)
    assert len(schedule) == len(set(schedule)) == 512
    assert len(reference) == len(set(reference)) == 80
    assert all(arm == 'b0' for _,arm,_ in reference)
    first = Counter()
    for i in range(0,len(schedule),2):
        m, arm, repeat = schedule[i]
        other, second, same = schedule[i+1]
        assert (m,repeat) == (other,same) and {arm,second} == {'b1','operational'}
        first[m,arm] += 1
    for family,m in policy['mission_by_family'].items():
        assert first[m,'b1'] == first[m,'operational'] == policy['repeats_by_family'][family]//2
    assert static_power(112) == pytest.approx((10,.9729089612))
    assert static_power(104)[1] < .95


def test_replication_statistics_reproduce_the_complete_prior_assessment():
    path = runner.ROOT / 'experiments/m6/confirmation-results'
    old = runner.read(runner.ROOT / 'experiments/m6/confirmation/protocol.json')
    prior_manifest = runner.load_cases(runner.ROOT / old['mission_manifest_path'])
    policy = {**old, 'repeats_by_family': dict.fromkeys(old['families'],48),
              'mission_by_family': {m['family']: m['id'] for m in prior_manifest['missions']}}
    for phase in ('primary','reference'):
        source = runner.read(path/phase/'results.json')
        schedule = list(map(tuple, source['plan']['schedule']))
        result = summarize(source['rows'],schedule,phase,policy)
        assert result == runner.summarize(source['rows'],schedule,phase,old)
        # Different SciPy builds round the same beta quantile a few ulps apart.
        # Check the archived report's fields and decisions exactly and only allow
        # this rounding for its floating-point values.
        archived = json.loads((path/phase/'assessment.json').read_bytes(),
                              parse_float=lambda value: pytest.approx(float(value), abs=1e-14, rel=0))
        assert result == archived


def test_closed_missing_or_duplicate_slots_cannot_authorize_adoption():
    policy = runner.read(study.PROTOCOL)
    schedule = runner.jobs('primary',policy)
    rows = []
    for i,(m,a,r) in enumerate(schedule):
        # Strong positive synthetic contrast in all four strata, including B1-only static timeouts.
        outcome = 'success' if a == 'operational' else 'timeout' if m == policy['mission_by_family']['static'] else 'collision'
        rows.append({'mission':m,'arm':a,'repeat':r,'outcome':outcome,'elapsed_s':30,'run_id':str(i),
                     'bag_sha256':{'bag.db3':str(i)},'shared_configuration':{}})
    assert runner.summarize(rows,schedule,'primary',policy)['decision'] == 'meets_preregistered_thresholds_on_this_warehouse'
    invalid = deepcopy(rows)
    invalid[-1]['outcome'] = 'missing'
    assert runner.summarize(invalid,schedule,'primary',policy)['decision'] == 'insufficient'
    rows[-1]['run_id'] = rows[0]['run_id']
    audited = runner.summarize(rows,schedule,'primary',policy)
    assert audited['integrity_errors'] and audited['decision'] == 'insufficient'


def test_model_and_m5_operation_admission_use_the_reachable_squash_release():
    policy = runner.read(study.PROTOCOL)
    ready, model = study.inherited_model(policy)
    prior = policy['previous_release_revision']
    report = json.loads(runner.committed_file(prior,'experiments/m6/confirmation-operations.json'))
    gate_path = 'experiments/m6/confirmation-development.json'
    gate_raw = runner.committed_file(prior,gate_path)
    identity = {'path':gate_path, 'sha256':hashlib.sha256(gate_raw).hexdigest(),
                'autonomy_revision':json.loads(gate_raw)['autonomy_revision']}
    study.operations_gate(report,identity,model,policy,ready['docker_image_id'])
    report['trials'][-1]['active_health_modes'].pop('amr2')
    with pytest.raises(ValueError,match='active candidate'):
        study.operations_gate(report,identity,model,policy,ready['docker_image_id'])
