"""Draw four warehouse routes using only the prior public commit and physical geometry."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from confirmation.generate_missions import MAP, ORIGINAL, check_world, swept_area

SEED = 'b4a6d2430ebbe14b265df659b1be138494385c59'
FAMILIES = ('static', 'crossing', 'head_on', 'blockage')
PREVIOUS = HERE.parent / 'confirmation/missions.json'


def pick(family, attempt, field, values):
    key = f'{SEED}/replication/{family}/{attempt}/{field}'.encode('ascii')
    index = int.from_bytes(hashlib.sha256(key).digest(), 'big') % len(values)
    return values[index]


def free_test(path, checksum):
    raster = path.read_bytes()
    if hashlib.sha256(raster).hexdigest() != checksum:
        raise ValueError('wrong warehouse map')
    magic, shape, maximum, pixels = raster.split(b'\n', 3)
    width, height = map(int, shape.split())
    if magic != b'P5' or maximum != b'255' or len(pixels) != width * height:
        raise ValueError('invalid map raster')
    def free(box):
        x0, y0, x1, y1 = box
        left, right = [math.floor((x + 3.18) / .05) for x in (x0, x1)]
        bottom, top = [math.floor((y + 16.9) / .05) for y in (y0, y1)]
        return (0 <= left <= right < width and 0 <= bottom <= top < height
                and all(min(pixels[r*width+left:r*width+right+1]) > 205
                        for r in range(height-1-top, height-bottom)))
    return free


def generate():
    original, previous = (json.loads(p.read_bytes()) for p in (ORIGINAL, PREVIOUS))
    free = free_test(MAP, original['map_sha256'])
    points = [p for spec in (original, previous) for p in spec['stations'].values()]
    # M3/M5 short goals from the original train-static origin, including the sequence waypoint.
    train = next(m for m in original['missions'] if m['id'] == 'train-static')
    x, y = original['stations'][train['from']]
    points.extend(([x + 4, y], [x + 6, y]))
    used_lines = {0: [], 1: []}
    for spec in (original, previous):
        for r in spec['missions']:
            a, b = (spec['stations'][r[k]] for k in ('from','to'))
            for axis in (0, 1):
                if a[axis] == b[axis]:
                    used_lines[axis].append(a[axis])
    stations, missions = {}, []
    for family in FAMILIES:
        for attempt in range(100000):
            def draw(field, values):
                return pick(family, attempt, field, values)
            if family == 'blockage':
                axis = 0
                # Interior shelf aisles. A temporary box spans the centreline and is removed on a timer.
                line = draw('cross_aisle', range(30,194)) / 4
                start = [line, draw('north', range(28,35))/4]
                goal = [line, -draw('south', range(28,35))/4]
                actor = {'size':[1.8,.6,1.], 'knots':[[0,line,draw('box_y', [-.25,0.,.25])]],
                         'remove_at':draw('release', range(23,28))}
            else:
                axis = 1
                line = draw('aisle', range(-58,94)) / 4
                west = draw('west', range(6,25)) / 4
                length = draw('length', range(184,197)) / 4
                start, goal = [west,line], [west+length,line]
                actor = None
                if family == 'crossing':
                    distance = draw('intersection', range(36,45)) / 4
                    x = west + distance
                    mid = round(distance/.45)
                    dy = draw('side',[-2.5,2.5])
                    actor = {'size':[.5,.5,1.3], 'knots':[[0,x,line-dy],[mid-4,x,line-dy],[mid+4,x,line+dy]]}
                if family == 'head_on':
                    start, goal = goal, start
                    x = start[0] - draw('distance', range(20,25))
                    actor = {'size':[.5,.5,1.3], 'knots':[[0,x,line],[2,x,line],[25,x+18.,line]]}
            if any(abs(line-old) < 1.25 for old in used_lines[axis]):
                continue
            if any(math.dist(a,b) < 1. for a in (start,goal) for b in points):
                continue
            if not free(swept_area(start,goal,.45,.45)):
                continue
            if actor:
                a, b = actor['knots'][0][1:], actor['knots'][-1][1:]
                if not free(swept_area(a,b,actor['size'][0]/2,actor['size'][1]/2)):
                    continue
            if family == 'blockage':
                # A shelf passage has occupied cells on both sides within 3 m of the block.
                # The map margin for through travel and clearance of the box was checked above.
                if any(free(swept_area([line+s*1.,0],[line+s*3.,0],0,.45)) for s in (-1,1)):
                    continue
            used_lines[axis].append(line)
            points.extend((start,goal))
            src, dst = family+'-origin', family+'-destination'
            stations.update({src:start,dst:goal})
            missions.append({'id':'replicate-'+family,'split':'test','family':family,'from':src,'to':dst,'actor':actor})
            break
        else:
            raise ValueError('no admissible geometry for '+family)
    return {**original,'stations':stations,'missions':missions}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write',action='store_true')
    parser.add_argument('--world',type=Path,help='check against the pinned Gazebo warehouse.world')
    args = parser.parse_args()
    spec = generate()
    if args.world:
        check_world(spec,args.world)
    encoded = (json.dumps(spec,indent=2)+'\n').encode()
    path = HERE/'missions.json'
    if args.write:
        path.write_bytes(encoded)
    elif path.read_bytes() != encoded:
        raise SystemExit('mission manifest differs from deterministic draw')
    print(hashlib.sha256(encoded).hexdigest())
