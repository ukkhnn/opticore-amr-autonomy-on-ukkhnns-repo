"""Draw the first physically admissible unused routes without reading navigation outcomes."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0,str(HERE.parent))
from multiroute import geometry as previous
from worldchecked.world import geometry_inventory, clear

SEED = 'fe48bc5a65b120fa944584966024ec73813ca70f'
USED = (*previous.USED, 'experiments/m6/multiroute/missions.json')
KIT = ROOT/'.cowork/m5/input/kit.tgz'


def generate(kit):
    prior = [json.loads((ROOT/name).read_bytes()) for name in USED]
    base = prior[0]
    points = [xy for p in prior for xy in p['stations'].values()]
    lines = [(p['stations'][m['from']],p['stations'][m['to']]) for p in prior for m in p['missions']]
    train = next(m for m in base['missions'] if m['id']=='train-static')
    x,y = base['stations'][train['from']]
    points.extend(([x+4,y],[x+6,y]))
    solids = geometry_inventory(kit)
    raster = previous.free_test(previous.MAP,base['map_sha256'])
    occupied = previous.occupied_test()
    def open_volume(a,b,hx,hy,height):
        area = previous.swept_area(a,b,hx,hy)
        return clear(solids,area,height) and raster(area)
    stations,missions = {},[]
    for route in (1,2):
        for family in previous.FAMILIES:
            for attempt in range(200000):
                # Keep the fourth study's geometry grammar, with a new domain and public seed.
                a,b,actor = previous.candidate(family,f'worldchecked/{SEED}/{route}',attempt)
                if any(math.dist(p,q)<1. for p in (a,b) for q in points):
                    continue
                if any(previous.lateral_duplicate(a,b,c,d) or previous.lateral_duplicate(c,d,a,b) for c,d in lines):
                    continue
                if not open_volume(a,b,.45,.45,1.5):
                    continue
                if actor:
                    hx,hy,h = actor['size']
                    knots = [p[1:] for p in actor['knots']]
                    if not all(open_volume(u,v,hx/2,hy/2,h) for u,v in zip(knots,knots[1:] or knots)):
                        continue
                    if abs(a[0]-knots[0][0])<=.45+hx/2 and abs(a[1]-knots[0][1])<=.45+hy/2:
                        continue
                if family=='blockage':
                    centre = actor['knots'][0][1:]
                    normal = (0,1) if a[1]==b[1] else (1,0)
                    if any(not any(occupied(previous.point(centre,normal,side*i*.05)) for i in range(20,81)) for side in (-1,1)):
                        continue
                key = f'worldchecked-{family}-{route}'
                src,dst = key+'-start',key+'-goal'
                stations.update({src:a,dst:b})
                missions.append({'id':key,'split':'test','family':family,'from':src,'to':dst,'actor':actor})
                points.extend((a,b)); lines.append((a,b))
                break
            else:
                raise ValueError(f'no feasible unused geometry for {family} draw {route}')
    return {**base,'stations':stations,'missions':missions}


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--kit',type=Path,default=KIT)
    parser.add_argument('--write',action='store_true')
    args = parser.parse_args()
    data = (json.dumps(generate(args.kit),indent=2)+'\n').encode()
    path = HERE/'missions.json'
    if args.write:
        path.write_bytes(data)
    elif path.read_bytes()!=data:
        raise ValueError('registered manifest differs from geometry draw')
    print(hashlib.sha256(data).hexdigest())
