"""Generate four follow-up missions from geometry and a public pre-study Git digest."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parents[3]
ORIGINAL = ROOT / "experiments/m2/missions.json"
MAP = ROOT / "packages/amr_lite/assets/maps/opticore_warehouse/warehouse_map.pgm"
OUTPUT = Path(__file__).with_name("missions.json")
# The tip recording all first-study goal receipts, before follow-up development.
SEED = "4530d22225f028dab8a51415f2efba2a75d1d530"


def draw(family, attempt, parameter, choices):
    key = f"{SEED}/{family}/{attempt}/{parameter}".encode("ascii")
    index = int.from_bytes(hashlib.sha256(key).digest(), "big") % len(choices)
    return choices[index]


def swept_area(start, end, half_x, half_y):
    return (min(start[0], end[0]) - half_x, min(start[1], end[1]) - half_y,
            max(start[0], end[0]) + half_x, max(start[1], end[1]) + half_y)


def generate():
    original = json.loads(ORIGINAL.read_bytes())
    raster = MAP.read_bytes()
    if hashlib.sha256(raster).hexdigest() != original["map_sha256"]:
        raise ValueError("unexpected warehouse raster")
    magic, shape, maximum, pixels = raster.split(b"\n", 3)
    width, height = map(int, shape.split())
    if magic != b"P5" or maximum != b"255" or len(pixels) != width * height:
        raise ValueError("unexpected warehouse map encoding")

    def free(area):
        x0, y0, x1, y1 = area
        left, right = [math.floor((x + 3.18) / .05) for x in (x0, x1)]
        bottom, top = [math.floor((y + 16.9) / .05) for y in (y0, y1)]
        if not (0 <= left <= right < width and 0 <= bottom <= top < height):
            return False
        return all(min(pixels[row*width+left:row*width+right+1]) > 205
                   for row in range(height - 1 - top, height - bottom))

    stations = {}
    missions = []
    # The two end-of-warehouse docks, their approach, and the south transit lane
    # supply parallel full-length motions. Use a distinct ordinate in each arm family.
    lane_centres = [-13.5, -13.25, -13.0, 10.5, 10.75, 11., 11.25, 11.5, 13.5, 13.75, 14., 14.25]
    prior_stations = list(original["stations"].values())
    for family in ("static", "crossing", "head_on", "blockage"):
        for attempt in range(1000):
            def pick(parameter, choices):
                return draw(family, attempt, parameter, choices)
            if family == "blockage":
                # Interior shelf gaps at map x=18.5 and 32.5 are separate from
                # the original two walled pinches at 11.5 and 46.5.
                x = pick("gap", [18.5, 32.5])
                start = [x, pick("north", [7.5, 7.75, 8., 8.25])]
                goal = [x, -pick("south", [7.25, 7.5, 7.75, 8.])]
                actor = {"size": [1.8, .6, 1.], "knots": [[0, x, pick("y", [-.2, 0., .2])]],
                         "remove_at": pick("remove", [23, 24, 25, 26, 27])}
            else:
                y = pick("lane", lane_centres)
                if any(abs(y - point[1]) < 1.25 for point in stations.values()):
                    continue
                start = [pick("west", [2.25, 2.5, 2.75, 3.25, 3.5]), y]
                goal = [pick("east", [50., 50.5, 51., 51.5, 52.]), y]
                actor = None
                if family == "crossing":
                    offset = pick("intersect", [9., 9.5, 10., 10.5, 11.])
                    x = start[0] + offset
                    # The reference intersection overlaps a nominal 0.45 m/s approach.
                    mid = round(offset / .45)
                    dy = pick("direction", [-2.5, 2.5])
                    actor = {"size": [.5, .5, 1.3],
                             "knots": [[0, x, y-dy], [mid-4, x, y-dy], [mid+4, x, y+dy]]}
                if family == "head_on":
                    start, goal = goal, start
                    x = start[0] - pick("distance", [20., 21., 22., 23., 24.])
                    actor = {"size": [.5, .5, 1.3], "knots": [[0, x, y], [2, x, y], [25, x+18., y]]}
            if not free(swept_area(start, goal, .45, .45)):
                continue
            if min(math.dist(p, q) for p in (start, goal) for q in prior_stations) < 1.:
                continue
            if actor:
                knots = actor["knots"]
                if not free(swept_area(knots[0][1:], knots[-1][1:], actor["size"][0]/2, actor["size"][1]/2)):
                    continue
            origin, destination = family + "-origin", family + "-destination"
            stations.update({origin: start, destination: goal})
            missions.append({"id": "confirm-" + family, "split": "test", "family": family,
                             "from": origin, "to": destination, "actor": actor})
            break
        else:
            raise ValueError(f"no admissible geometry for {family}")
    return {**original, "stations": stations, "missions": missions}


def check_world(spec, path):
    """Check swept robot and actor rectangles against the pinned Gazebo world."""
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != "13cc2f4a829f1a54a4e4aa23db8bff2ac333407a411425d8435c60aaf520de9a":
        raise ValueError("unexpected Gazebo world")
    boxes = []
    for model in ElementTree.fromstring(raw).iter("model"):
        if model.get("name") == "ground_plane":
            continue
        for link in model.findall("link"):
            for collision in link.findall("collision"):
                x, y, z, roll, pitch, yaw = map(float, model.findtext("pose").split())
                if roll or pitch or link.findtext("pose") or collision.findtext("pose"):
                    raise ValueError("unsupported collision pose")
                box = collision.findtext("geometry/box/size")
                if box:
                    dx, dy, dz = map(float, box.split())
                    hx = (abs(math.cos(yaw))*dx + abs(math.sin(yaw))*dy) / 2
                    hy = (abs(math.cos(yaw))*dy + abs(math.sin(yaw))*dx) / 2
                else:
                    hx = hy = float(collision.findtext("geometry/cylinder/radius"))
                    dz = float(collision.findtext("geometry/cylinder/length"))
                if z - dz / 2 <= 1.5:
                    centre = (x - 3., y - 15.)
                    boxes.append((model.get("name"), swept_area(centre, centre, hx, hy)))
    for case in spec["missions"]:
        start, goal = [spec["stations"][case[k]] for k in ("from", "to")]
        regions = [swept_area(start, goal, .45, .45)]
        actor = case["actor"]
        if actor:
            regions.append(swept_area(actor["knots"][0][1:], actor["knots"][-1][1:],
                                      actor["size"][0]/2, actor["size"][1]/2))
        for x0, y0, x1, y1 in regions:
            for name, (l, b, r, t) in boxes:
                if x1 >= l and r >= x0 and y1 >= b and t >= y0:
                    raise ValueError(f"{case['id']}: swept geometry intersects {name}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true", help="write the manifest; default checks exact bytes")
    parser.add_argument("--world", type=Path, help="also verify physical clearance against the pinned warehouse.world")
    args = parser.parse_args()
    spec = generate()
    if args.world:
        check_world(spec, args.world)
    encoded = (json.dumps(spec, indent=2) + "\n").encode()
    if args.write:
        OUTPUT.write_bytes(encoded)
    elif OUTPUT.read_bytes() != encoded:
        raise SystemExit("confirmation manifest differs from its geometric generator")
    print(hashlib.sha256(encoded).hexdigest())


if __name__ == "__main__":
    main()
