"""Randomize a route per pair, preserve family-level paired inference, and audit the two passage routes."""
from collections import Counter
import hashlib
import json


def jobs(mode, policy):
    if mode not in ('primary', 'reference'):
        raise ValueError('unknown multiroute phase')
    def key(label, family, repeat):
        return hashlib.sha256(f"{policy['schedule_seed']}/multiroute/{mode}/{label}/{family}/{repeat}".encode('ascii')).digest()
    pairs = []
    for family, routes in policy['routes_by_family'].items():
        n = policy['repeats_by_family'][family] if mode == 'primary' else policy['reference_repeats_per_family']
        arm_order = sorted(range(n), key=lambda r: key('arm',family,r))
        first = set(arm_order[:n//2])
        for repeat in range(n):
            route = routes[key('route',family,repeat)[0] % 2]
            arms = policy['primary_arms'] if repeat in first else policy['primary_arms'][::-1]
            if mode == 'reference':
                arms = [policy['reference_arm']]
            pairs.append((key('order',family,repeat), [(route,arm,repeat) for arm in arms]))
    return [job for _,pair in sorted(pairs) for job in pair]


def summarize(rows, schedule, mode, policy):
    from replication.scores import summarize as previous
    if [(r['mission'],r['arm'],r['repeat']) for r in rows] != schedule or schedule != jobs(mode,policy):
        raise ValueError('missing, reordered, duplicate, or incorrect route slot')
    families = {m:f for f,routes in policy['routes_by_family'].items() for m in routes}
    # Both arms of each randomized route draw enter the same family stratum, sharing the repeat ID.
    family_rows = [{**row,'mission':families[row['mission']]} for row in rows]
    family_schedule = [(families[m],a,r) for m,a,r in schedule]
    assessment = previous(family_rows,family_schedule,mode,{**policy,'mission_by_family':{f:f for f in policy['families']}})
    if mode == 'primary':
        assessment['family_strata_in_order'] = assessment.pop('missions_in_order')
        route = {(families[m],r):m for m,_,r in schedule}
        for t in assessment['paired_success_times']:
            t['mission'] = route[t['mission'],t['repeat']]
    assessment['route_counts'] = {m:{arm:dict(Counter(r['outcome'] for r in rows if r['mission']==m and r['arm']==arm))
                                     for arm in sorted({a for mission,a,_ in schedule if mission==m})} for m in families}
    return assessment


def passage_gate(native, passage, policy, mode, index_sha256):
    """Bind the separately measured physical trajectories to every scheduled head-on slot."""
    routes = policy['routes_by_family']['head_on']
    if (passage['index_sha256'] != index_sha256 or
            passage['manifest_sha256_by_mission'] != dict.fromkeys(routes,policy['mission_manifest_sha256'])):
        raise ValueError('passage report does not authenticate its native index and head-on manifest')
    original = [r for r in native['rows'] if r['mission'] in routes]
    geom = passage['trials']
    if len(original) != len(geom):
        raise ValueError('missing or surplus head-on passage slot')
    counts = {}
    for source, measured in zip(original,geom):
        if (any(source.get(k) != measured.get(k) for k in ('mission','arm','repeat','outcome','run_id'))
                or measured['directory'] != source.get('directory',source['mission'])):
            raise ValueError('wrong passage slot or raw run identity')
        known = isinstance(measured.get('moving_lateral_pass'),bool)
        collision = source['outcome']=='collision'
        if known and collision and not isinstance(measured.get('stationary_contact'),bool):
            raise ValueError('missing stationary-contact measurement')
        if measured.get('moving_lateral_pass') and (collision or not known):
            raise ValueError('a contact cannot be a clean moving pass')
        bucket = counts.setdefault(source['mission'],{}).setdefault(source['arm'],Counter())
        bucket.update({'scheduled':1,'unmeasured':int(not known),'pass':int(measured.get('moving_lateral_pass') is True),
                       'pass_and_arrive':int(measured.get('moving_lateral_pass') is True and source['outcome']=='success'),
                       'arrive':int(source['outcome']=='success'),'contact':int(collision),
                       'stationary_contact':int(measured.get('stationary_contact') is True)})
    if counts != passage['by_route'] or set(counts) != set(routes):
        raise ValueError('passage aggregates differ from the measurements')
    arms = set(policy['primary_arms']) if mode=='primary' else {policy['reference_arm']}
    if any(set(d)!=arms for d in counts.values()):
        raise ValueError('missing head-on arm')
    return counts
