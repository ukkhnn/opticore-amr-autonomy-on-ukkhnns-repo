"""Exercise the registered two-route mixture and the independent operational passage gate."""
from collections import Counter
from copy import deepcopy
import sys

import pytest
import run_comparison as runner
from multiroute import design, geometry, study
from multiroute.power import power

sys.path.insert(0, str(runner.ROOT/'scripts/m6'))
import audit_multiroute as audit
import publish_confirmation as publish


def test_admissible_geometry_schedule_and_sizes_are_frozen():
    p=runner.read(study.PROTOCOL)
    assert geometry.generate()==runner.load_cases(runner.ROOT/p['mission_manifest_path'])
    for mode in ('primary','reference'):
        seq=runner.jobs(mode,p)
        assert len(seq)==len(set(seq))==(1040 if mode=='primary' else 80)
        counts=Counter(m for m,a,_ in seq if a in ('b1','b0'))
        assert len(counts)==8 and all(counts.values())
        for f,routes in p['routes_by_family'].items():
            assert sum(counts[m] for m in routes)==(p['repeats_by_family'][f] if mode=='primary' else 20)
        if mode=='primary':
            first=Counter()
            family={m:f for f,ms in p['routes_by_family'].items() for m in ms}
            for i in range(0,len(seq),2):
                ma,a,ra=seq[i];mb,b,rb=seq[i+1]
                assert ma==mb and ra==rb and {a,b}=={'operational','b1'}
                first[family[ma],a]+=1
            for f,n in p['repeats_by_family'].items():
                assert first[f,'b1']==first[f,'operational']==n//2
    sensitivity=power(232,96)
    assert sensitivity['static_b1_only_min']==11 and sensitivity['static_timeout']==pytest.approx(.9549191437)
    assert sensitivity['dynamic_completion']==pytest.approx(.9790293803)


@pytest.mark.parametrize("registered_protocol", [study.PROTOCOL, runner.ROOT/"experiments/m6/sixth/protocol.json",
                                                  runner.ROOT/"experiments/m6/seventh/protocol.json"])
def test_missing_geometry_slot_or_tampered_counts_cannot_promote(tmp_path, registered_protocol):
    policy=runner.read(registered_protocol)
    report={'scope':'fixture','evidence':{}}
    for mode in ('primary','reference'):
        directory=tmp_path/mode;directory.mkdir();schedule=runner.jobs(mode,policy)
        rows=[{'mission':m,'arm':a,'repeat':r,'outcome':'missing'} for m,a,r in schedule]
        native={'plan':{'mode':mode,'evidence':{},'schedule':[list(j) for j in schedule]},'rows':rows}
        runner.save(directory/'plan.json',{'plan':native['plan']});runner.save(directory/'results.json',native)
        runner.save(directory/'assessment.json',runner.summarize(rows,schedule,mode,policy))
        index=runner.file_hash(directory/'results.json');routes=policy['routes_by_family']['head_on'];trials=[];group={}
        for row in rows:
            if row['mission'] in routes:
                trials.append({**row,'directory':row['mission'],'run_id':None})
                c=group.setdefault(row['mission'],{}).setdefault(row['arm'],Counter())
                c.update({'scheduled':1,'unmeasured':1,'pass':0,'pass_and_arrive':0,'contact':0,'stationary_contact':0,'arrive':0})
        passage={'index_sha256':index,'manifest_sha256_by_mission':dict.fromkeys(routes,policy['mission_manifest_sha256']),
                 'trials':trials,'by_route':group};out=tmp_path/(mode+'.json');runner.save(out,passage)
        report[mode]=publish.verify_phase(directory,mode,policy,{},set(),set());report[mode]['session']={'started_unix':0}
        report[mode]['passages']=audit.verify(directory,out,policy,mode)
        assert report[mode]['passages']['head_on_slots_verified']==(192 if mode=='primary' else 20)
        altered=deepcopy(passage);altered['trials'].pop()
        with pytest.raises(ValueError,match='missing or surplus'):design.passage_gate(native,altered,policy,mode,index)
        altered=deepcopy(passage);altered['by_route'][routes[0]][next(iter(altered['by_route'][routes[0]]))]['unmeasured']-=1
        with pytest.raises(ValueError,match='aggregates'):design.passage_gate(native,altered,policy,mode,index)
    report['operational_adoption']=audit.deployment(report,policy)
    assert report['operational_adoption']['decision']=='retain_b1'
    assert '0/520' in publish.markdown(report,('primary','reference'))
    # Even a nominal statistics pass cannot waive measurement or stationary-contact conditions.
    report['primary']['native_decision']='meets_preregistered_thresholds_on_this_warehouse'
    counts=report['primary']['passages']['by_route'];routes=policy['routes_by_family']['head_on']
    for route in routes:
        counts[route]['operational']['unmeasured']=0
        counts[route]['operational']['pass_and_arrive']=1
    assert audit.deployment(report,policy)['decision']=='adopt_on_registered_warehouse'
    for key,value in [('unmeasured',1),('stationary_contact',1),('pass_and_arrive',0)]:
        changed=deepcopy(report);changed['primary']['passages']['by_route'][routes[1]]['operational'][key]=value
        assert audit.deployment(changed,policy)['decision']=='retain_b1'


def test_family_mixture_recovers_observed_paired_endpoint_in_all_slots():
    p=runner.read(study.PROTOCOL);schedule=runner.jobs('primary',p);rows=[]
    for i,(m,a,r) in enumerate(schedule):
        group=next(f for f,ms in p['routes_by_family'].items() if m in ms)
        candidate=a=='operational'
        outcome=('success' if candidate else 'arrival_outside_radius') if group=='static' else ('success' if candidate else 'collision')
        rows.append({'mission':m,'arm':a,'repeat':r,'outcome':outcome,'physical_goal_error_m':.15 if candidate else .5,
                     'shared_configuration':{},'elapsed_s':40,'run_id':str(i),'bag_sha256':{'raw.db3':str(i)}})
    result=runner.summarize(rows,schedule,'primary',p)
    assert result['metrics']['static_timeout']['interval_95'][1]==pytest.approx(.0187107845)
    assert result['decision']=='insufficient' and len(result['route_counts'])==8
    assert result['metrics']['dynamic_completion']['paired_estimate']==1
    assert result['metrics']['all_contacts']['paired_estimate']==-.75
    for row in rows:
        if row['mission'] in p['routes_by_family']['static'] and row['arm']=='b1':row['outcome']='timeout'
    assert runner.summarize(rows,schedule,'primary',p)['decision']=='meets_preregistered_thresholds_on_this_warehouse'
    rows[1]['mission']=rows[0]['mission']+'-wrong'
    with pytest.raises(ValueError,match='incorrect route slot'):runner.summarize(rows,schedule,'primary',p)
