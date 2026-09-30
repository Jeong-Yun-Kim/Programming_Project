"""Selection regressions without connecting to or advancing a CARLA server."""

import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('full_mission_route', ROOT / 'scripts/select_full_mission_route.py')
route = importlib.util.module_from_spec(spec)
spec.loader.exec_module(route)


class Location:
    def __init__(self, x, y=0, z=0):
        self.x, self.y, self.z = x, y, z

    def distance(self, other):
        return math.sqrt((self.x-other.x)**2 + (self.y-other.y)**2 + (self.z-other.z)**2)

    def __sub__(self, other):
        return Location(self.x-other.x, self.y-other.y, self.z-other.z)


def waypoint(x, yaw=0, road=1, lane=-1, identifier=None):
    transform = SimpleNamespace(location=Location(x), rotation=SimpleNamespace(yaw=yaw))
    transform.get_forward_vector = lambda: Location(math.cos(math.radians(yaw)), math.sin(math.radians(yaw)))
    return SimpleNamespace(transform=transform, road_id=road, section_id=0, lane_id=lane,
                           s=x, lane_width=3.5, is_junction=False, lane_type='Driving',
                           id=x if identifier is None else identifier)


def test_coordinate_convention_and_wrapped_heading():
    w = waypoint(-164.732, -179.914)
    w.transform.location.y = -95.142
    p = route.pose(w.transform)
    assert p['y'] == 95.142
    assert p['yaw'] == pytest.approx(math.radians(179.914))
    assert route.angle_delta(179, -179) == 2
    assert route.angle_delta(-539.9, -179.9) == pytest.approx(0)


def test_signal_matching_rejects_adjacent_lane_and_interpolates_stop_distance():
    path = [waypoint(x) for x in range(0, 22, 2)]
    light = {'actor_id': 12, 'opendrive_id': 'signal-id', 'state_at_survey': 'Red'}
    pairs = [(light, waypoint(7)), (dict(light, actor_id=13), waypoint(7, lane=1)),
             (dict(light, actor_id=14), waypoint(7, yaw=180)),
             (dict(light, actor_id=15), waypoint(7, road=2))]
    events = route.route_signals(path, route.cumulative_distances(path), pairs)
    assert len(events) == 1
    assert events[0]['actor_id'] == 12
    assert events[0]['distance_from_start_m'] == 7


def test_graph_explores_branches_but_rejects_discontinuity_and_cycles():
    a, b, c, d, gap = [waypoint(x) for x in (0, 2, 4, 6, 50)]
    a.next = lambda _: [b]
    b.next = lambda _: [c, d, gap]
    c.next = lambda _: [a]
    d.next = lambda _: []
    paths, evidence = route.enumerate_paths(a, 2, 100, 100)
    assert [[w.id for w in p] for p in paths] == [[0, 2, 6], [0, 2, 4]]
    assert len(evidence['rejected_discontinuities']) == 1
    assert not evidence['search_truncated']


def test_curves_are_separate_and_small_heading_noise_is_not_a_curve():
    path = [waypoint(i*2, yaw=0 if i<15 else min((i-15)*4, 90) if i<60 else 90-min((i-60)*4,90))
            for i in range(95)]
    found, heading = route.curves(path, route.cumulative_distances(path))
    assert len(found) == 2
    assert found[0]['start_distance_m'] == 30
    assert found[1]['start_distance_m'] == 120
    assert heading == 180


def test_first_traffic_light_cannot_be_hidden_by_a_later_light():
    path = [waypoint(i*2, yaw=0 if i<15 else min((i-15)*4,90) if i<70 else 90-min((i-70)*4,90))
            for i in range(130)]
    pairs = [({'actor_id':i,'opendrive_id':str(i),'state_at_survey':'Red'},path[index])
             for i,index in [(11,4),(12,60)]]
    lanelets = SimpleNamespace(check=lambda _: {'status':'connected'})
    result = route.evaluate(path,pairs,{'kind':'measured_paved_space','both_sides_available':True},lanelets,True)
    assert result['traffic_light']['actor_id'] == 11
    assert not result['eligible']
    assert 'traffic light too close to start' in result['rejection_reasons']
    assert 'no completed clear curve before first light' in result['rejection_reasons']


def test_appending_preserves_existing_scenarios_and_refuses_overwrite(tmp_path):
    target = tmp_path/'scenarios.yaml'
    original = (ROOT/'configs/scenarios.yaml').read_text()
    target.write_text(original)
    scenario = dict(map='Town05',start_pose={'x':1},goal_pose={'x':2})
    route.append_scenario(target,scenario)
    assert target.read_text().startswith(original.rstrip('\n')+'\n')
    document = yaml.safe_load(target.read_text())
    before = yaml.safe_load(original)
    for key in ('straight_30m','curve_01'):
        assert document['scenarios'][key] == before['scenarios'][key]
    with pytest.raises(ValueError,match='already exists'):
        route.append_scenario(target,scenario)


def test_installed_town05_geometry_and_lanelet_regression():
    carla = pytest.importorskip('carla')
    xodr = Path.home()/'carla/CarlaUE4/Content/Carla/Maps/OpenDrive/Town05.xodr'
    osm = Path.home()/'autoware_data/maps/Town05/lanelet2_map.osm'
    if not xodr.exists() or not osm.exists():
        pytest.skip('Local map fixtures unavailable')
    pytest.importorskip('lanelet2')
    road_map = carla.Map('Town05', xodr.read_text())
    start = road_map.get_waypoint(carla.Location(-164.732,-95.142,0.3))
    paths,evidence = route.enumerate_paths(start,2,160,30000)
    west = next(p for p in paths if any(w.road_id==415 for w in p))
    found,_ = route.curves(west,route.cumulative_distances(west))
    assert found[0]['start_distance_m'] == pytest.approx(70,abs=.1)
    assert found[0]['heading_change_deg'] > 85
    lanelets = route.LaneletSurvey(osm)
    assert lanelets.error is None
    assert lanelets.check(west)['status'] == 'connected'
    assert not evidence['search_truncated']


def mission_path(first_curve=40):
    # Two measured turns, with a long straight after the first controlling light.
    path=[]
    for x in range(0,262,2):
        yaw=0 if x<first_curve else min((x-first_curve)*3,90)
        if x>=180: yaw=90-min((x-180)*3,90)
        path.append(waypoint(x,yaw=yaw))
    signals=[({'actor_id':42,'opendrive_id':'test','state_at_survey':'Red'},path[55])]
    return path,signals


def test_disconnected_static_graph_does_not_reject_measured_parking():
    path,signals=mission_path()
    static=SimpleNamespace(check=lambda _:dict(status='disconnected',route_service_verified=False))
    result=route.evaluate(path,signals,dict(kind='barrier_lot',both_sides_available=True),static,False)
    assert result['eligible']
    assert result['initial_straight_m']==40
    assert result['lanelet2_static']['status']=='disconnected'
    assert result['autoware']['status']=='not_verified'
    assert not result['original_start_preserved']


def test_early_curve_is_rejected_even_with_parking_and_connected_static_graph():
    path,signals=mission_path(first_curve=12)
    result=route.evaluate(path,signals,dict(kind='barrier_lot',both_sides_available=True),None,False)
    assert not result['eligible']
    assert 'initial straight less than 30m' in result['rejection_reasons']


def test_vehicle_footprint_requires_measured_ground_and_does_not_treat_terrain_as_empty():
    from full_mission_parking import ParkingSurvey
    survey=ParkingSurvey.__new__(ParkingSurvey)
    survey.length,survey.width,survey.height=5.8,2.8,1.49
    survey.obstacles=[];survey.failures=route.Counter();survey.clearance_ray_count=0
    survey.carla=SimpleNamespace(Location=Location,LaneType=SimpleNamespace(Driving='Driving'))
    survey.map=SimpleNamespace(get_waypoint=lambda *a,**k:None)
    survey.world=SimpleNamespace(cast_ray=lambda *a:[])
    survey.ground=lambda *a:(0.0,'Terrain')
    survey.barrier_hit=lambda *a:False
    assert survey.footprint(0,0,0,0,lot=False) is None
    assert survey.footprint(0,0,0,0,lot=True)['ground_sample_count']>=30
    survey.ground=lambda *a:None
    assert survey.footprint(0,0,0,0,lot=True) is None
    survey.ground=lambda *a:(1.2,'Car')
    assert survey.footprint(0,0,0,0,lot=True) is None


def test_slot_must_not_overlap_a_driving_lane():
    from full_mission_parking import ParkingSurvey
    survey=ParkingSurvey.__new__(ParkingSurvey)
    survey.length,survey.width,survey.height=5.8,2.8,1.49
    survey.obstacles=[];survey.failures=route.Counter()
    survey.carla=SimpleNamespace(Location=Location,LaneType=SimpleNamespace(Driving='Driving'))
    survey.map=SimpleNamespace(get_waypoint=lambda *a,**k:object())
    survey.ground=lambda *a:(0,'Roads')
    assert survey.footprint(0,0,0,0,lot=True) is None


def test_obstacle_rectangles_detect_containment_and_rotated_overlap():
    import numpy as np
    from full_mission_parking import rectangles_overlap
    axes=(np.array([1,0]),np.array([0,1]))
    rotated=(np.array([.707,.707]),np.array([-.707,.707]))
    assert rectangles_overlap(np.array([0,0]),axes,(2.9,1.4),(np.array([0,0]),axes,(20,20)))
    assert rectangles_overlap(np.array([0,0]),axes,(2.9,1.4),(np.array([2,1]),rotated,(1,1)))
    assert not rectangles_overlap(np.array([0,0]),axes,(2.9,1.4),(np.array([8,0]),axes,(1,1)))


def test_reverse_graph_retains_actual_forward_driving_order():
    a,b,c=[waypoint(x) for x in (0,2,4)]
    a.previous=lambda _:[];b.previous=lambda _:[a];c.previous=lambda _:[b]
    paths,_=route.enumerate_paths(c,2,50,50,reverse=True)
    assert [w.id for w in reversed(paths[0])]==[0,2,4]


def test_barrier_preview_ignores_only_identified_barrier_hits_and_never_by_label_alone():
    from full_mission_parking import ParkingSurvey
    s=ParkingSurvey.__new__(ParkingSurvey)
    s.model_open_barriers=True
    s.barriers=[SimpleNamespace(bounding_box=SimpleNamespace(location=Location(5,5,1),
        rotation=SimpleNamespace(yaw=90),extent=Location(2,.06,.5)))]
    hit=SimpleNamespace(label='Static',location=Location(5,6,1.500001))
    assert s.barrier_hit(hit)  # Tolerate CARLA float error at the measured bbox top.
    assert not s.barrier_hit(SimpleNamespace(label='Car',location=hit.location))
    assert not s.barrier_hit(SimpleNamespace(label='Static',location=Location(8,6,1)))
    s.model_open_barriers=False
    assert not s.barrier_hit(hit)
