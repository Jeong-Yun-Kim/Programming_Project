"""Local-XY Lanelet2 signal evidence; no guessed OpenDRIVE-to-regulatory IDs."""
import hashlib
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


def load_mapping(path):
    """Resolve the verified overlay relative to its mapping file, including legacy absolute paths."""
    path = Path(path).resolve()
    document = yaml.safe_load(path.read_text())
    document['map_path'] = str(path.parent / Path(document['map_path']).expanduser())
    if 'source_map' in document:
        document['source_map'] = str(Path(document['source_map']).expanduser())
    return document


def tags(element):
    return {t.get('k'): t.get('v') for t in element.findall('tag')}


def project(point, path):
    best = None
    distance = 0.0
    for a, b in zip(path, path[1:]):
        dx, dy = b['x']-a['x'], b['y']-a['y']
        length = math.hypot(dx, dy)
        if length < 1e-9:
            continue
        u = max(0., min(1., ((point['x']-a['x'])*dx+(point['y']-a['y'])*dy)/length**2))
        error = math.hypot(point['x']-a['x']-u*dx, point['y']-a['y']-u*dy)
        value = dict(error_m=error, s_m=distance+u*length, yaw=math.atan2(dy, dx))
        if best is None or error < best['error_m']:
            best = value
        distance += length
    if best is None:
        raise ValueError('At least two distinct path points required')
    return best


class SignalMap:
    def __init__(self, path):
        self.path = Path(path)
        self.root = ET.parse(path).getroot()
        self.nodes = {int(n.get('id')): n for n in self.root.findall('node')}
        self.ways = {int(w.get('id')): w for w in self.root.findall('way')}
        self.relations = {int(r.get('id')): r for r in self.root.findall('relation')}

    def points(self, way):
        return [dict(x=float(t['local_x']), y=float(t['local_y']), z=float(t.get('ele', 0)))
                for n in self.ways[way].findall('nd')
                for t in [tags(self.nodes[int(n.get('ref'))])]]

    def bounds(self, lane):
        r = self.relations[lane]
        members = {m.get('role'): int(m.get('ref')) for m in r.findall('member') if m.get('type') == 'way'}
        return self.points(members['left']), self.points(members['right'])

    def center(self, lane):
        left, right = self.bounds(lane)
        # Town05 paired boundary samples share sample indices; do not silently
        # truncate an unsupported map with different left/right discretization.
        if len(left) != len(right):
            raise ValueError(f'Lane {lane}: unequal boundary sampling requires resampling')
        return [dict(x=(a['x']+b['x'])/2, y=(a['y']+b['y'])/2, z=(a['z']+b['z'])/2)
                for a, b in zip(left, right)]

    def matching_lane(self, stop, route_lanes):
        matches = []
        for lane in route_lanes:
            hit = project(stop, self.center(lane))
            angle = abs((hit['yaw']-stop['yaw']+math.pi) % (2*math.pi)-math.pi)
            if hit['error_m'] < .75 and angle < math.radians(20):
                matches.append((hit['error_m'], lane, angle))
        if not matches:
            raise ValueError('No route lane matches stop position AND driving direction')
        matches.sort()
        if len(matches) > 1 and abs(matches[0][0]-matches[1][0]) < .05:
            raise ValueError('Ambiguous route lane at stop line')
        return dict(lanelet_id=matches[0][1], center_error_m=matches[0][0], heading_error_rad=matches[0][2])

    def regulatory_match(self, stop, route_lanes):
        lane = self.matching_lane(stop, route_lanes)
        choices = []
        for member in self.relations[lane['lanelet_id']].findall('member'):
            if member.get('role') != 'regulatory_element':
                continue
            reg = self.relations[int(member.get('ref'))]
            if tags(reg).get('subtype') != 'traffic_light':
                continue
            for m in reg.findall('member'):
                if m.get('role') != 'ref_line':
                    continue
                points = self.points(int(m.get('ref')))
                hit = project(stop, points)
                perpendicular = abs(math.cos(hit['yaw']-stop['yaw']))
                if hit['error_m'] < 1 and perpendicular < .35:
                    choices.append(dict(**lane, regulatory_id=int(reg.get('id')),
                        publish_id=int(reg.get('id')), stop_line_id=int(m.get('ref')),
                        stop_line=points, stop_line_error_m=hit['error_m']))
        if len(choices) != 1:
            raise ValueError(f"Lane {lane['lanelet_id']}: expected one matching traffic-light regulatory element, found {len(choices)}")
        return choices[0]


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verify_mapping(document, map_path):
    if sha256(map_path) != document['map_sha256']:
        raise ValueError('Mapping hash differs from active Lanelet2 map')
    road = SignalMap(map_path)
    for signal in document['signals']:
        match = road.regulatory_match(signal['carla_stop_pose'], document['route_lanelet_ids'])
        if any(match[k] != signal[k] for k in ('publish_id', 'regulatory_id', 'lanelet_id', 'stop_line_id')):
            raise ValueError('Mapping ID or route-lane membership mismatch')
    return road
