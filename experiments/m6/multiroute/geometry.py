"""Draw two fresh routes per family from the occupied/free warehouse raster, before outcomes."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))
from confirmation.generate_missions import MAP, check_world, swept_area
from replication.generate_missions import free_test

SEED = '22c8b78f0be06d90567d01339ad8ca5e65e0b74c'
FAMILIES = ('static', 'crossing', 'head_on', 'blockage')
USED = ('experiments/m2/missions.json', 'experiments/m6/confirmation/missions.json',
        'experiments/m6/replication/missions.json', 'experiments/m6/motion-development-missions.json',
        'experiments/m6/headon-passage-development-missions.json')


def digest_key(*fields):
    return hashlib.sha256('/'.join(map(str, (SEED, 'multiroute', *fields))).encode('ascii')).digest()


def point(a, unit, distance):
    return [round(a[i] + distance * unit[i], 6) for i in (0, 1)]


def lateral_duplicate(a, b, c, d):
    """Exclude nearby, substantially overlapping paths in either direction, including mild slopes."""
    dx, dy = b[0]-a[0], b[1]-a[1]
    length = math.hypot(dx, dy)
    u = (dx/length, dy/length)
    def project(p):
        x, y = p[0]-a[0], p[1]-a[1]
        return x*u[0]+y*u[1], -x*u[1]+y*u[0]
    (s0,v0), (s1,v1) = sorted((project(c),project(d)))
    if s1-s0 < 1e-8:
        return False
    left, right = max(s0,0), min(s1,length)
    if right-left < .65*min(length,math.dist(c,d)):
        return False
    offsets = [v0+(v1-v0)*(s-s0)/(s1-s0) for s in (left,right)]
    return max(map(abs,offsets)) < .95


def occupied_test():
    _, shape, _, pixels = MAP.read_bytes().split(b'\n', 3)
    width, height = map(int,shape.split())
    def occupied(p):
        x = math.floor((p[0]+3.18)/.05)
        y = math.floor((p[1]+16.9)/.05)
        return 0 <= x < width and 0 <= y < height and pixels[(height-1-y)*width+x] < 65
    return occupied


def candidate(family, route, attempt):
    def draw(key, values):
        return values[int.from_bytes(digest_key(family, route, attempt, key), 'big') % len(values)]
    if family == 'blockage':
        axis = draw('axis', ((1,0), (0,1)))
        side = draw('direction', (-1,1))
        u = (side*axis[0],side*axis[1])
        centre = [draw('x',range(-2,217))/4,draw('y',range(-55,92))/4]
        start = point(centre,u,-draw('before',range(28,35))/4)
        goal = point(centre,u,draw('after',range(28,35))/4)
        box = [.6,1.8,1.] if axis[0] else [1.8,.6,1.]
        return start, goal, {'size':box, 'knots':[[0,*centre]], 'remove_at':draw('release', range(23,28))}
    west = [draw('west',range(4,29))/4,draw('lane',range(-59,94))/4]
    east = [west[0]+draw('length',range(184,197))/4,west[1]+draw('slope',range(-6,7))/4]
    start, goal = (east,west) if draw('orientation',(0,1)) else (west,east)
    length = math.dist(start,goal)
    u = ((goal[0]-start[0])/length, (goal[1]-start[1])/length)
    v = (-u[1],u[0])
    actor = None
    if family == 'crossing':
        along = draw('intersection',range(36,45))/4
        x = point(start,u,along)
        dy = draw('side',(-2.5,2.5))
        first,last = point(x,v,-dy),point(x,v,dy)
        mid = round(along/.45)
        actor = {'size':[.5,.5,1.3], 'knots':[[0,*first],[mid-4,*first],[mid+4,*last]]}
    elif family == 'head_on':
        first = point(start,u,draw('distance',range(20,25)))
        last = point(first,u,-18.)
        actor = {'size':[.5,.5,1.3], 'knots':[[0,*first],[2,*first],[25,*last]]}
    return start,goal,actor


def generate():
    previous = [json.loads((ROOT/p).read_bytes()) for p in USED]
    base = previous[0]
    free = free_test(MAP,base['map_sha256'])
    occupied = occupied_test()
    points = [p for spec in previous for p in spec['stations'].values()]
    train = next(m for m in base['missions'] if m['id']=='train-static')
    x,y = base['stations'][train['from']]
    points.extend(([x+4,y],[x+6,y]))
    lines = [(s['stations'][m['from']],s['stations'][m['to']]) for s in previous for m in s['missions']]
    stations,missions = {},[]
    for route in (1,2):
        for family in FAMILIES:
            for attempt in range(100000):
                a,b,actor = candidate(family,route,attempt)
                if any(math.dist(x,y) < 1 for x in (a,b) for y in points):
                    continue
                if not free(swept_area(a,b,.45,.45)):
                    continue
                if any(lateral_duplicate(a,b,c,d) or lateral_duplicate(c,d,a,b) for c,d in lines):
                    continue
                if actor:
                    start, end = (row[1:] for row in (actor['knots'][0], actor['knots'][-1]))
                    if not free(swept_area(start,end,actor['size'][0]/2,actor['size'][1]/2)):
                        continue
                if family == 'blockage':
                    centre = actor['knots'][0][1:]
                    normal = (0,1) if a[1]==b[1] else (1,0)
                    if any(not any(occupied(point(centre,normal,side*i*.05)) for i in range(20,81)) for side in (-1,1)):
                        continue
                key = f'multiroute-{family}-{route}'
                src,dst = key+'-start',key+'-goal'
                stations.update({src:a,dst:b})
                missions.append({'id':key,'split':'test','family':family,'from':src,'to':dst,'actor':actor})
                lines.append((a,b))
                points.extend((a,b))
                break
            else:
                raise ValueError(f'no admissible geometry for {family} route {route}')
    return {**base,'stations':stations,'missions':missions}


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world',type=Path,help='verify all swept boxes against the pinned warehouse.world')
    parser.add_argument('--write',action='store_true')
    args=parser.parse_args()
    spec=generate()
    if args.world:
        check_world(spec,args.world)
    encoded=(json.dumps(spec,indent=2)+'\n').encode()
    output=HERE/'missions.json'
    if args.write:
        output.write_bytes(encoded)
    elif output.read_bytes()!=encoded:
        raise ValueError('stored manifest differs from the geometric draw')
    print(hashlib.sha256(encoded).hexdigest())
