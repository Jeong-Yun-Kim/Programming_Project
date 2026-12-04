#!/usr/bin/env python3
"""Audit original map; create opt-in signal annotations without changing lane geometry."""
import argparse
from pathlib import Path
import math
import shutil
import sys
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/project_support'))
from project_support.traffic_signal_mapping import SignalMap, tags, sha256, verify_mapping


def intersection(boundary, stop):
    f = (math.cos(stop['yaw']), math.sin(stop['yaw']))
    found = []
    for a, b in zip(boundary, boundary[1:]):
        da = (a['x']-stop['x'])*f[0]+(a['y']-stop['y'])*f[1]
        db = (b['x']-stop['x'])*f[0]+(b['y']-stop['y'])*f[1]
        if da*db <= 0 and abs(da-db) > 1e-8:
            u = da/(da-db)
            found.append({k: a[k]+u*(b[k]-a[k]) for k in ('x', 'y', 'z')})
    if len(found) != 1:
        raise ValueError('Stop normal does not uniquely intersect lane boundary')
    return found[0]


def prepare(source, destination):
    source, destination = Path(source), Path(destination)
    if source.resolve() == destination.resolve():
        raise ValueError('Original map must not be overwritten')
    source_hash = sha256(source)
    road = SignalMap(source)
    survey = yaml.safe_load((ROOT/'configs/generated/conditional/full_mission_01_survey.yaml').read_text())
    candidate = yaml.safe_load((ROOT/'configs/generated/validation/candidate_0136_verified/validation.yaml').read_text())['candidate']
    validated = yaml.safe_load((ROOT/'configs/generated/validation/candidate_0136_verified/autoware_route_validation.yaml').read_text())
    lanes = validated['accepted_lanelet_ids']
    existing = [r for r in road.relations.values() if tags(r).get('subtype') == 'traffic_light']
    identifier = max(int(e.get('id')) for e in road.root if e.get('id'))
    def new_id():
        nonlocal identifier
        identifier += 1
        return identifier
    def add_way(points, attributes):
        nodes = []
        for point in points:
            nid = new_id(); nodes.append(nid)
            # Local projector consumes local_x/local_y. Lat/lon are placeholders,
            # not a fabricated geographic conversion.
            n = ET.SubElement(road.root, 'node', id=str(nid), lat='0', lon='0', version='1', visible='true')
            for k, v in [('local_x', point['x']), ('local_y', point['y']), ('ele', point['z'])]:
                ET.SubElement(n, 'tag', k=k, v=str(v))
        wid = new_id(); w = ET.SubElement(road.root, 'way', id=str(wid), version='1', visible='true')
        for nid in nodes: ET.SubElement(w, 'nd', ref=str(nid))
        for k, v in attributes.items(): ET.SubElement(w, 'tag', k=k, v=str(v))
        return wid
    xodr = ET.parse(Path.home()/'carla/CarlaUE4/Content/Carla/Maps/OpenDrive/Town05.xodr').getroot()
    records = []
    for light in candidate['all_traffic_lights']:
        odid = light['opendrive_id']; stop = light['stop_pose']
        if odid not in ('2413', '2395'): continue
        known = next(x for x in survey['traffic_lights'] if x['opendrive_id'] == odid)
        try:
            mapped = road.regulatory_match(stop, lanes)
            origin = 'existing_original_regulatory_element'
        except ValueError:
            if existing:
                raise  # Never guess around an incompatible pre-existing signal map.
            match = road.matching_lane(stop, lanes)
            boundary = [intersection(b, stop) for b in road.bounds(match['lanelet_id'])]
            stop_id = add_way(boundary, {'type': 'stop_line'})
            spec = next(s for s in xodr.findall('.//signal') if s.get('id') == odid)
            actor = known['actor_pose']; width = float(spec.get('width'))
            # Visualization proxy anchored at measured actor origin using XODR
            # signal width. Planner stopping uses the measured stop line only.
            shape = [dict(x=actor['x']+sign*width/2*math.cos(actor['yaw']),
                          y=actor['y']+sign*width/2*math.sin(actor['yaw']), z=actor['z']) for sign in (-1, 1)]
            lamp_id = add_way(shape, {'type': 'traffic_light', 'subtype': 'red_yellow_green',
                'height': spec.get('height'), 'simulation_proxy': 'actor_origin_xodr_width'})
            rid = new_id()
            reg = ET.SubElement(road.root, 'relation', id=str(rid), version='1', visible='true')
            ET.SubElement(reg, 'member', type='way', ref=str(lamp_id), role='refers')
            ET.SubElement(reg, 'member', type='way', ref=str(stop_id), role='ref_line')
            for k, v in [('type', 'regulatory_element'), ('subtype', 'traffic_light')]: ET.SubElement(reg, 'tag', k=k, v=v)
            ET.SubElement(road.relations[match['lanelet_id']], 'member', type='relation', ref=str(rid), role='regulatory_element')
            mapped = dict(**match, regulatory_id=rid, publish_id=rid, stop_line_id=stop_id, stop_line=boundary, stop_line_error_m=0.)
            origin = 'added_to_validation_copy_from_live_stop_pose_and_original_lane_bounds'
        records.append(dict(opendrive_id=odid, survey_actor_id=known['actor_id'],
            actor_id_scope='historical survey only; rediscover by OpenDRIVE ID at runtime',
            carla_actor_pose=known['actor_pose'], carla_stop_pose=stop,
            candidate_distance_m=light['distance_from_start_m'], origin=origin, **mapped))
    destination.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(road.root); ET.ElementTree(road.root).write(destination, encoding='utf-8', xml_declaration=True)
    document = {
        'schema_version': 1,
        'source_map': str(source),
        'source_map_sha256': source_hash,
        'original_traffic_light_regulatory_count': len(existing),
        'map_path': str(destination.relative_to(destination.parent.parent)),
        'map_sha256': sha256(destination),
        'source_opendrive_sha256': survey['opendrive_sha256'],
        'route_lanelet_ids': lanes,
        'signals': records,
        'mapping_status': 'OFFLINE_GEOMETRY_VERIFIED_LIVE_PENDING',
        'visual_geometry_note': (
            'Lamp line is an explicit actor-origin/XODR-width proxy, not measured lamp-face geometry.'),
    }
    verify_mapping(document, destination)
    assert sha256(source) == source_hash
    output = destination.parent.parent/'traffic_signal_mapping.yaml'
    output.write_text(yaml.safe_dump(document, sort_keys=False))
    for name in ('pointcloud_map.pcd', 'map_projector_info.yaml'):
        target = destination.parent/name
        if not target.exists():
            if name.endswith('.pcd'): target.symlink_to(source.parent/name)
            else: shutil.copyfile(source.parent/name, target)
    print(yaml.safe_dump(document, sort_keys=False))
    return document


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=Path.home()/'autoware_data/maps/Town05/lanelet2_map.osm')
    parser.add_argument('--output', type=Path, default=ROOT/'configs/generated/traffic_signals/Town05/lanelet2_map.osm')
    a = parser.parse_args(); prepare(a.source, a.output)
