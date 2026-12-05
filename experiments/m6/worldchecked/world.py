"""Resolve every collision in the registered warehouse and test conservative swept volumes in map coordinates."""
from collections import Counter
from dataclasses import dataclass
import hashlib
import math
from pathlib import Path
import tarfile
from xml.etree import ElementTree as ET

SOURCE = 'm2-pilot/upstream/ros2_ws/src/amr_bringup/'
INPUTS = {
    'worlds/warehouse.world': '13cc2f4a829f1a54a4e4aa23db8bff2ac333407a411425d8435c60aaf520de9a',
    'models/pickup/model.config': 'd3499b0adb4dce33998532a7a41225cfb9f50e56b8e3b453a9354d8c6aa2b022',
    'models/pickup/model.sdf': 'd9974d5036af9487a65d41d42f7726b0f0388cdd2eabf70fee6176a0e053e415',
    'models/standing_person/model.config': '5867d0c4417ded2c20d6d70857ac638eb5c16b460a0af3140dc9552c2f9e5a34',
    'models/standing_person/model.sdf': '731e562d4bbff116c4b1161754edec62a7ee329559153fd5dce35c6f8bb3dfc0',
    'urdf/amr_robot.urdf.xacro': 'c4d33d6b0c3ae4ae1437aa516016052679ba9d10ba28b431ec0d2696af362cfe',
}


def pose(element):
    p = element.find('pose')
    if p is None:
        return (0., 0., 0., 0.)
    x, y, z, roll, pitch, yaw = map(float, p.text.split())
    if p.attrib or roll or pitch:
        raise ValueError('unsupported SDF pose')
    return x, y, z, yaw


def compose(parent, child):
    x, y, z, yaw = parent
    a, b, c, angle = child
    return (x+a*math.cos(yaw)-b*math.sin(yaw), y+a*math.sin(yaw)+b*math.cos(yaw), z+c, yaw+angle)


@dataclass(frozen=True)
class Collider:
    model: str
    source: str
    bounds: tuple


def geometry_inventory(kit):
    """Read only pinned archive members, including each referenced model.config and selected SDF."""
    with tarfile.open(kit) as stream:
        raw = {p: stream.extractfile(SOURCE+p).read() for p in INPUTS}
    if {p: hashlib.sha256(data).hexdigest() for p, data in raw.items()} != INPUTS:
        raise ValueError('warehouse or robot source differs from the pinned physical pilot')
    world = ET.fromstring(raw['worlds/warehouse.world']).find('world')
    solids = []
    floors = []
    includes = []
    def children(root, origin, source):
        for model in root.findall('model'):
            if model.findall('.//collision') or model.findall('.//include'):
                visit(model, compose(origin, pose(model)), model.attrib['name'], source)
        for inc in root.findall('include'):
            uri = inc.findtext('uri')
            if not uri.startswith('model://') or set(e.tag for e in inc)-{'name','uri','pose'}:
                raise ValueError('unsupported included model')
            folder = 'models/'+uri.removeprefix('model://')+'/'
            config = ET.fromstring(raw[folder+'model.config'])
            version, = config.findall('sdf')
            model, = ET.fromstring(raw[folder+version.text]).findall('model')
            if pose(model) != (0,0,0,0):
                raise ValueError('unsupported nonidentity included model pose')
            includes.append(inc.findtext('name'))
            visit(model,compose(origin,pose(inc)),inc.findtext('name'), 'include')
    def visit(model, origin, name, source):
        children(model, origin, source)
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                x,y,z,yaw = compose(compose(origin,pose(link)),pose(collision))
                shape, = collision.find('geometry')
                if shape.tag == 'plane':
                    if name != 'ground_plane' or z != 0 or shape.findtext('normal').split() != ['0','0','1']:
                        raise ValueError('unexpected support plane')
                    floors.append(name)
                    continue
                if shape.tag == 'box':
                    dx,dy,dz = map(float,shape.findtext('size').split())
                    c,s = abs(math.cos(yaw)),abs(math.sin(yaw))
                    hx,hy = (c*dx+s*dy)/2,(s*dx+c*dy)/2
                elif shape.tag == 'cylinder':
                    hx = hy = float(shape.findtext('radius'))
                    dz = float(shape.findtext('length'))
                else:
                    raise ValueError('unsupported collider '+shape.tag)
                # Robot / actor coordinates use the registered map-to-world translation (3,15).
                x -= 3.; y -= 15.
                solids.append(Collider(name, source, (x-hx,y-hy,z-dz/2,x+hx,y+hy,z+dz/2)))
    children(world,(0.,0.,0.,0.),'direct')
    low = Counter(c.source for c in solids if c.bounds[2] <= 1.5 and c.bounds[5] >= 0)
    if len(includes)!=7 or floors!=['ground_plane'] or low != {'direct':52,'include':13}:
        raise ValueError('incomplete warehouse collision inventory')
    return solids


def clear(solids, area, height):
    x0,y0,x1,y1 = area
    for solid in solids:
        l,b,zmin,r,t,zmax = solid.bounds
        if zmax >= 0 and zmin <= height and x0 <= r and x1 >= l and y0 <= t and y1 >= b:
            return False
    return True
