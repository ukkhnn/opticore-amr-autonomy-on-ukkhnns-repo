"""Exercise the fifth study's world geometry, frozen qualifications and evidence binding without dispatch."""
from collections import Counter
import json
import os
from pathlib import Path
import sys

import numpy as np
import pytest

import run_comparison as runner
from multiroute.design import passage_gate
from worldchecked import geometry, study
from worldchecked.world import geometry_inventory, clear

sys.path.insert(0,str(runner.ROOT/'scripts/m6'))
import audit_multiroute as audit


def test_schedule_is_fresh_and_preserves_inference():
    p=runner.read(study.PROTOCOL)
    prior=runner.read(geometry.HERE.parent/'multiroute/protocol.json')
    for key in ('families','repeats_by_family','reference_repeats_per_family','deadline_sim_s',
                'primary_wall_hours','reference_wall_hours','physical_arrival_radius_m',
                'operations_headon_requirements','scoring_sha256','replication_scoring_sha256'):
        assert p[key]==prior[key]
    old_ids={m for routes in prior['routes_by_family'].values() for m in routes}
    assert p['schedule_seed']!=prior['schedule_seed'] and p['mission_manifest_sha256']!=prior['mission_manifest_sha256']
    for phase in ('primary','reference'):
        jobs=runner.jobs(phase,p)
        assert len(jobs)==len(set(jobs))==(1040 if phase=='primary' else 80)
        assert not old_ids.intersection(m for m,_,_ in jobs)
        count=Counter(m for m,_,_ in jobs)
        assert len(count)==8 and min(count.values())>0
        if phase=='primary':
            assert all((a,r)==(b,s) and {u,v}=={'b1','operational'}
                       for (a,u,r),(b,v,s) in zip(jobs[::2],jobs[1::2]))


def test_full_warehouse_recovers_fault_and_new_draw():
    kit=Path(os.environ.get('M5_PILOT_KIT',geometry.KIT))
    if not kit.exists():
        pytest.skip('pinned M2 pilot kit required for physical world regression')
    solids=geometry_inventory(kit)
    low=Counter(c.source for c in solids if c.bounds[2]<=1.5 and c.bounds[5]>=0.)
    assert low=={'direct':52,'include':13}
    old=runner.read(geometry.HERE.parent/'multiroute/missions.json')
    starts=[old['stations'][m['from']] for m in old['missions']]
    def blocked(objects):
        return [p for p in starts if not clear(objects,geometry.previous.swept_area(p,p,.45,.45),1.5)]
    assert not blocked([c for c in solids if c.source=='direct'])
    assert len(blocked(solids))==1 and blocked(solids)==blocked([c for c in solids if c.model=='forklift_1'])
    new=geometry.generate(kit)
    assert new==runner.read(geometry.HERE/'missions.json')
    for m in new['missions']:
        a,b=(new['stations'][m[tag]] for tag in ('from','to'))
        assert clear(solids,geometry.previous.swept_area(a,b,.45,.45),1.5)
    for name in geometry.USED:
        spec=runner.read(geometry.ROOT/name)
        for m in new['missions']:
            a,b=[new['stations'][m[tag]] for tag in ('from','to')]
            for old in spec['missions']:
                c,d=[spec['stations'][old[tag]] for tag in ('from','to')]
                assert not geometry.previous.lateral_duplicate(a,b,c,d)
                assert not geometry.previous.lateral_duplicate(c,d,a,b)


def test_same_qualified_candidate_and_preflight_report_required(tmp_path):
    p=runner.read(study.PROTOCOL)
    image=runner.read(geometry.ROOT/p['development_gate_path'])['docker_image_id']
    publication = runner.read(geometry.HERE.parent / 'worldchecked-results/verification.json')
    revision = publication['evidence']['autonomy_revision']
    evidence=study.evidence_at(revision,p['development_gate_path'],p['operations_report_path'],p,image)
    assert evidence['preregistered_revision']==study.PREREGISTERED
    assert all(evidence[name]['autonomy_revision']==p['frozen_candidate'] for name in ('development_gate','operations_report'))
    with pytest.raises(ValueError,match='registered candidate'):
        study.evidence_at(revision,'experiments/m6/replication-development.json',p['operations_report_path'],p,image)
    with pytest.raises(FileNotFoundError):
        study.with_preflight(evidence,tmp_path,p,verify_raw=False)
    (tmp_path/'report.json').write_text('{}')
    item=study.with_preflight(evidence,tmp_path,p,verify_raw=False)['preflight_report']
    assert item=={'path':'preflight/report.json','sha256':runner.file_hash(tmp_path/'report.json')}
    (tmp_path/'report.json').write_text('{"verdict":"passed"}')
    assert study.with_preflight(evidence,tmp_path,p,verify_raw=False)['preflight_report']!=item


def test_false_pass_or_missing_stationary_measurement_cannot_publish():
    p=runner.read(study.PROTOCOL)
    route=p['routes_by_family']['head_on'][0]
    source={'mission':route,'arm':'operational','repeat':8,'outcome':'collision','directory':'case','run_id':'distinct'}
    geom={'index_sha256':'index','manifest_sha256_by_mission':dict.fromkeys(p['routes_by_family']['head_on'],p['mission_manifest_sha256']),
          'trials':[{**source,'moving_lateral_pass':False}]}
    with pytest.raises(ValueError,match='missing stationary'):
        passage_gate({'rows':[source]},geom,p,'primary','index')
    geom['trials'][0].update(moving_lateral_pass=True,stationary_contact=False)
    with pytest.raises(ValueError,match='contact cannot'):
        passage_gate({'rows':[source]},geom,p,'primary','index')
    geom['trials'] += geom['trials']
    with pytest.raises(ValueError,match='surplus'):
        passage_gate({'rows':[source]},geom,p,'primary','index')


def test_measured_pass_and_actual_arrival_error_are_separately_audited(tmp_path,monkeypatch):
    # Development fixture: a clear moving pass can still finish outside the arrival radius.
    t=np.arange(0,12.01,.05)
    robot=np.column_stack((t,t,np.minimum(1.,t/2.)))
    monkeypatch.setattr(audit,'native_track',lambda folder:robot)
    run={'run_id':'fixture','id':'public','start':[0.,0.],'goal':[15.,0.],'goal_stamp':0.,'actor':{'size':[.5,.5,1.3]}}
    (tmp_path/'run.json').write_text(json.dumps(run))
    (tmp_path/'episodes.csv').write_text('run_id,termination_reason,collision_known,contact_source,collision,started,ended\n'
                                         'fixture,arrived,1,gazebo_contacts,0,0,12\n')
    (tmp_path/'actor.jsonl').write_text(''.join(json.dumps({'action':'observed','elapsed':float(s),'world_xy':[13.-float(s),15.]})+'\n' for s in t))
    row={'run_id':'fixture','mission':'public','detail':'arrived','outcome':'arrival_outside_radius',
         'physical_goal_error_m':float(np.hypot(3,1))}
    assert audit.trajectory_metrics(tmp_path,row)['moving_lateral_pass'] is True
    with pytest.raises(ValueError,match='terminal pose'):
        audit.trajectory_metrics(tmp_path,{**row,'physical_goal_error_m':.1})


def test_reference_requires_same_closed_primary(tmp_path):
    e={'preflight_report':{'sha256':'first'}}
    with pytest.raises(ValueError,match='closed registered'):
        study.check_primary_closed(tmp_path,e)
    (tmp_path/'assessment.json').write_text('{}')
    (tmp_path/'plan.json').write_text(json.dumps({'plan':{'mode':'primary','evidence':e}}))
    study.check_primary_closed(tmp_path,e)
    with pytest.raises(ValueError,match='differ'):
        study.check_primary_closed(tmp_path,{'preflight_report':{'sha256':'second'}})
