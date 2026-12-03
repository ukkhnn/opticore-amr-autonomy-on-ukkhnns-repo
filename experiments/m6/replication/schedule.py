"""Specify a balanced within-family arm order and a SHA-256 permutation of adjacent pairs."""
import hashlib


def jobs(mode, policy, by_family):
    if mode not in ('primary', 'reference') or set(by_family) != set(policy['families']):
        raise ValueError('wrong phase or mission families')
    seed = policy['schedule_seed']
    def key(purpose, family, repeat):
        return hashlib.sha256(f'{seed}/replication/{mode}/{purpose}/{family}/{repeat}'.encode('ascii')).digest()
    pairs = []
    for family in policy['families']:
        mission = by_family[family]
        n = policy['repeats_by_family'][family] if mode == 'primary' else policy['reference_repeats_per_family']
        arm_order = sorted(range(n), key=lambda i: key('arm', family, i))
        first = set(arm_order[:n//2])
        for repeat in range(n):
            arms = policy['primary_arms'] if repeat in first else policy['primary_arms'][::-1]
            if mode == 'reference':
                arms = [policy['reference_arm']]
            pairs.append((key('sequence', family, repeat), [(mission, arm, repeat) for arm in arms]))
    return [job for _, pair in sorted(pairs) for job in pair]
