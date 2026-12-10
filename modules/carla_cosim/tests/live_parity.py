"""Compare an installed C++ DAG with the Python bridge on a disposable CARLA world."""
import argparse
from collections import Counter, defaultdict, deque
from contextlib import contextmanager
import json
import os
from pathlib import Path
import random
import signal
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace

import carla
import numpy as np
from google.protobuf import text_format
from cyber.proto.clock_pb2 import Clock
from cyber.proto.dag_conf_pb2 import DagConfig
from cyber.python.cyber_py3 import cyber
from modules.carla_cosim.carla_cosim_config_pb2 import CarlaCosimConfig as Config
from modules.common_msgs.chassis_msgs.chassis_pb2 import Chassis
from modules.common_msgs.control_msgs.control_cmd_pb2 import ControlCommand
from modules.common_msgs.external_command_msgs import command_status_pb2 as status
from modules.common_msgs.external_command_msgs.lane_follow_command_pb2 import LaneFollowCommand
from modules.common_msgs.localization_msgs.localization_pb2 import LocalizationEstimate
from modules.common_msgs.perception_msgs.perception_obstacle_pb2 import PerceptionObstacles
from modules.common_msgs.perception_msgs.traffic_light_detection_pb2 import TrafficLightDetection
from modules.common_msgs.planning_msgs.planning_pb2 import ADCTrajectory
from modules.common_msgs.planning_msgs.planning_command_pb2 import PlanningCommand
from modules.common_msgs.routing_msgs.routing_pb2 import RoutingResponse
from modules.common_msgs.sensor_msgs.pointcloud_pb2 import PointCloud
from modules.common_msgs.sensor_msgs.sensor_image_pb2 import Image
from modules.compass.onboard.executor_component.carla_planning_frame_pb2 import CarlaPlanningFrame
ROOT = Path(__file__).resolve().parents[1]
# Only this comparison process imports the Python implementation.
REFERENCE_ROOT = Path(os.environ.get('CARLA_COSIM_PYTHON_REF', ROOT.parents[1] / 'carla_cosim_python')).resolve()
if not (REFERENCE_ROOT / 'cosim/__init__.py').is_file():
    raise SystemExit(f'Python reference missing at {REFERENCE_ROOT}. Set CARLA_COSIM_PYTHON_REF '
                     'to the reference checkout or run tests/run_cpp.sh --smoke.')
sys.path.insert(0, str(REFERENCE_ROOT))
from cosim import compass_lidar, compass_surface, msgs, truth, vehicle, world_setup


class Inbox:
    def __init__(self):
        self.condition = threading.Condition()
        self.data = defaultdict(lambda: deque(maxlen=48))
        self.count = Counter()

    def put(self, msg, key):
        with self.condition:
            self.data[key].append(msg)
            self.count[key] += 1
            self.condition.notify_all()

    def get(self, key, predicate=lambda _: True, timeout=15):
        end = time.monotonic() + timeout
        with self.condition:
            while True:
                for msg in reversed(self.data[key]):
                    if predicate(msg):
                        return msg
                remain = end - time.monotonic()
                assert remain > 0, f'missing {key}, received {dict(self.count)}'
                self.condition.wait(remain)


def actors(world):
    return {a.id for a in world.get_actors() if a.type_id.startswith(('vehicle.', 'walker.', 'controller.', 'sensor.'))}


@contextmanager
def mainboard(conf, world, invalid=False, via_launcher=False):
    """Change channels and periods through the DAG only. Never touch the shipped conf."""
    with tempfile.TemporaryDirectory(prefix='carla-parity-') as temp:
        path = Path(temp)
        config = path / 'test.pb.txt'
        config.write_text(text_format.MessageToString(conf))
        dag = text_format.Parse((ROOT / 'dag/carla_cosim.dag').read_text(), DagConfig())
        dag.module_config[0].components[0].config.config_file_path = str(config)
        dag_path = path / 'test.dag'
        dag_path.write_text(text_format.MessageToString(dag))
        env = {k: v for k, v in os.environ.items() if k not in ('CARLA_HOST', 'CARLA_PORT', 'CARLA_TM_PORT')}
        env.update(GLOG_log_dir=temp, GLOG_alsologtostderr='1', APOLLO_CONF_PATH=f'{ROOT.parents[1]}:' + env['APOLLO_CONF_PATH'])
        before = str(world.get_settings())
        assert not actors(world), 'use a disposable CARLA world without actors'
        with (path / 'component.log').open('w+') as log:
            cmd = ([str(ROOT/'scripts/start_mainboard.sh'), '--bridge-only', '--conf', str(config)] if via_launcher
                   else ['mainboard', '-d', str(dag_path), '-p', 'carla_parity'])
            proc = subprocess.Popen(cmd, env=env, cwd=temp, stdout=log, stderr=log)
            try:
                yield proc
            finally:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
                    raise
                log.seek(0)
                content = log.read()
                if via_launcher:
                    content += "".join(f.read_text(errors="replace") for f in path.glob("carla_cosim.log.INFO.*"))
                for line in content.splitlines():
                    if any(k in line for k in ('Finished ticks=', 'invalid co-simulation', 'initialization failed', 'co-simulation stopped:', 'Loaded /tmp/', 'CARLA route built', 'Failed to load')):
                        print(line)
                if invalid:
                    assert proc.returncode and 'invalid co-simulation configuration' in content, content[-1500:]
                else:
                    assert proc.returncode == 0 and 'co-simulation stopped:' not in content, content[-1500:]
                assert str(world.get_settings()) == before and not actors(world), 'world settings/actors not restored'


def point(p):
    return [p.x, p.y, p.z]


def same_box(actual, ref):
    assert (actual.id, actual.type, actual.sub_type) == (ref.id, ref.type, ref.sub_type)
    for field in ('position', 'anchor_point', 'velocity', 'acceleration'):
        np.testing.assert_allclose(point(getattr(actual, field)), point(getattr(ref, field)), atol=3e-4)
    np.testing.assert_allclose([point(p) for p in actual.polygon_point], [point(p) for p in ref.polygon_point], atol=3e-4)
    for field in ('length', 'width', 'height', 'theta', 'confidence', 'timestamp'):
        assert abs(getattr(actual, field) - getattr(ref, field)) < 3e-4, field


def compare_snapshot(world, ego, frame):
    loc = frame.localization
    h = loc.header
    snapshot = world.get_snapshot()
    state = vehicle.ego_state(snapshot.find(ego.id), vehicle.measure_geometry(ego), 0)
    expected = msgs.localization(state, h.timestamp_sec, h.sequence_num)
    for field in ('position', 'linear_velocity', 'linear_acceleration', 'angular_velocity', 'linear_acceleration_vrf', 'angular_velocity_vrf', 'euler_angles'):
        np.testing.assert_allclose(point(getattr(loc.pose, field)), point(getattr(expected.pose, field)), atol=3e-4, err_msg=field)
    q = lambda m: np.array([m.qw, m.qx, m.qy, m.qz])
    assert abs(abs(q(loc.pose.orientation) @ q(expected.pose.orientation)) - 1.) < 1e-6
    ids = [a.id for a in world.get_actors() if a.type_id.startswith(('vehicle.', 'walker.'))]
    reference = truth.TruthSource(world, ego.id, 1000).objects(snapshot, state.position, ids, h.timestamp_sec)
    boxes = {b.id: b for b in msgs.obstacles(reference, h.timestamp_sec, h.sequence_num).perception_obstacle}
    assert boxes and {b.id for b in frame.obstacles.perception_obstacle} == boxes.keys()
    for b in frame.obstacles.perception_obstacle:
        same_box(b, boxes[b.id])
    return state, len(boxes)


def trajectory(t, module='compass_carla'):
    msg = ADCTrajectory(gear=Chassis.GEAR_DRIVE)
    msg.header.timestamp_sec = t
    msg.header.module_name = module
    for i in (0, 1):
        msg.trajectory_point.add(relative_time=i, v=1).path_point.x = i
    return msg


def command(t, plan_stamp=None, module='compass_carla', throttle=29):
    cmd = ControlCommand(throttle=throttle, gear_location=Chassis.GEAR_DRIVE)
    cmd.header.timestamp_sec = t
    if plan_stamp is not None:
        cmd.debug.input_debug.localization_header.timestamp_sec = t
        cmd.debug.input_debug.trajectory_header.timestamp_sec = plan_stamp
        cmd.debug.input_debug.trajectory_header.module_name = module
    return cmd


def check_compass(conf, world, inbox, writers):
    frame = inbox.get('frame')
    ego = next(a for a in world.get_actors().filter('vehicle.*') if a.attributes.get('role_name') == 'hero')
    assert ego.type_id == 'vehicle.lincoln.mkz'
    # Compare CPython's seeded shuffle and choice with the simulation actors.
    rng = random.Random(conf.seed)
    origin = ego.get_location()
    spawns = [p for p in world.get_map().get_spawn_points() if p.location.distance(origin) > conf.traffic_ego_clearance_m]
    rng.shuffle(spawns)
    candidates = sorted((b for b in world.get_blueprint_library().filter('vehicle.*') if int(b.get_attribute('number_of_wheels')) == 4), key=lambda b:b.id)
    traffic = sorted((a for a in world.get_actors().filter('vehicle.*') if a.id != ego.id), key=lambda a:a.id)
    assert len(traffic) == conf.traffic_vehicles
    for actor, spawn in zip(traffic, spawns):
        assert actor.type_id == rng.choice(candidates).id and actor.get_location().distance(spawn.location) < 2
    state, boxes = compare_snapshot(world, ego, frame)
    h = frame.localization.header
    route = compass_surface.DrivableRoute(carla, world, ego, SimpleNamespace(end=None, distance_m=60.))
    points, distance = route.frame(state.position, h.timestamp_sec, h.sequence_num)
    np.testing.assert_allclose([point(p) for p in frame.drivable_surface.point], [point(p) for p in points.point], rtol=0, atol=3e-4)
    np.testing.assert_allclose([(p.x, p.y) for p in frame.route_preview], list(route.preview()), rtol=0, atol=3e-4)
    assert abs(frame.distance_to_destination_m - distance) < .001 and frame.target_speed_mps == 3
    assert frame.drivable_surface.header.module_name == 'carla_drivable_surface'
    lights = dict(truth.TrafficLightSource(carla, world, conf.map_file).lights())
    assert lights and {l.id: l.color for l in frame.traffic_lights.traffic_light} == lights
    assert inbox.get('clock', lambda m: abs(m.clock * 1e-9 - h.timestamp_sec) < 1e-6)
    previous = h.sequence_num
    for variant in ('valid', 'wrong_plan_module', 'stale_plan', 'wrong_input_module', 'stale_localization', 'valid', 'estop'):
        f = inbox.get('frame', lambda m: m.localization.header.sequence_num > previous)
        h = f.localization.header
        previous = h.sequence_num
        t = h.timestamp_sec
        plan = trajectory(t - .05 if variant == 'stale_plan' else t, 'other' if variant == 'wrong_plan_module' else 'compass_carla')
        plan.estop.is_estop = variant == 'estop'
        writers['plan'].write(plan)
        writers['control'].write(command(t - .05 if variant == 'stale_localization' else t, t, 'other' if variant == 'wrong_input_module' else 'compass_carla'))
        chassis = inbox.get('chassis', lambda m: m.header.sequence_num == previous + 1)
        expected = (29., 0.) if variant == 'valid' else (0., 100.)
        np.testing.assert_allclose([chassis.throttle_percentage, chassis.brake_percentage], expected, atol=.001, err_msg=variant)
        assert abs(chassis.header.timestamp_sec - t - conf.fixed_delta_s) < 1e-6
    return dict(surface_points=points.width, preview_points=len(frame.route_preview), truth_boxes=boxes,
                traffic_signals=len(lights), feedback_cases=7)


def check_truth(conf, world, inbox, writers):
    second = inbox.get('request', lambda m: m.command_id >= 2)
    assert second.target_speed == 4.5 and second.end_pose.x == 8 and second.end_pose.y == 12
    assert abs(second.end_pose.heading - .7) < 1e-8
    route = PlanningCommand()
    route.lane_follow_command.header.module_name = 'parity-route'
    writers['route'].write(route)
    response = inbox.get('relay')
    assert response == route.lane_follow_command
    seq = inbox.get('pose').header.sequence_num
    ob = inbox.get('obstacles', lambda m: m.header.sequence_num > seq)
    assert ob.header.module_name == 'perception_obstacle' and ob.perception_obstacle
    h = ob.header
    writers['plan'].write(trajectory(h.timestamp_sec + .01, 'planning'))
    writers['control'].write(command(h.timestamp_sec, h.timestamp_sec + .01, 'planning', 21))
    applied = inbox.get('chassis', lambda m: m.header.sequence_num == h.sequence_num + 1)
    assert abs(applied.throttle_percentage - 21) < .001
    writers['control'].write(command(applied.header.timestamp_sec, throttle=37))
    next_tick = inbox.get('chassis', lambda m: m.header.sequence_num == h.sequence_num + 2)
    assert abs(next_tick.throttle_percentage - 37) < .001
    return dict(route_request=second.command_id, route_relay=True, truth_boxes=len(ob.perception_obstacle), control_fallback=True)


def configure_sensors(conf, case):
    conf.mode = 'sensor'
    conf.planning_period_s = .1
    conf.execution = Config.LOCKSTEP
    conf.route_enabled = False
    conf.traffic_vehicles = conf.traffic_walkers = 0
    if case == 'collision':
        conf.mode = 'truth'
        conf.planning_timeout_s = .02
        conf.control_timeout_s = .02
    elif case in ('compass_tm', 'truth_tm', 'stream_tm'):
        conf.driver = Config.AUTOPILOT
        conf.mode = 'compass' if case == 'compass_tm' else ('truth' if case == 'truth_tm' else 'sensor')
        conf.execution = Config.STREAM if case == 'stream_tm' else Config.LOCKSTEP
        conf.route_enabled = True
        conf.planning_timeout_s = .1
        if case == 'stream_tm':
            conf.publish_cameras = False
            conf.publish_chase_camera = False
    elif case == 'stack':
        conf.mode = 'compass'
        conf.route_enabled = True
        conf.startup_hold_s = .5
        conf.max_sim_s = 4
        conf.planning_timeout_s = 2.
        conf.control_timeout_s = 1.
        conf.clock_settle_s = .003
    elif case in ('left', 'right', 'straight'):
        conf.execution = Config.STREAM
        conf.route_enabled = True
        conf.mission = case
        conf.publish_cameras = False
        conf.publish_raw_lidar = False
        conf.max_sim_s = 3
    elif case == 'stream_truth':
        conf.mode = 'truth'
        conf.execution = Config.STREAM
        conf.traffic_vehicles = 3
        conf.max_sim_s = 1.5
        conf.truth_period_s = .05
    elif case == 'goal':
        conf.mode = 'compass'
        conf.route_enabled = True
        conf.route_distance_m = 1
        conf.goal_radius_m = 4
        conf.startup_hold_s = .3
        conf.max_sim_s = 20
        conf.stop_at_goal = True
        conf.planning_timeout_s = .1
    elif case == 'lidar':
        conf.publish_cameras = False
        conf.publish_raw_lidar = conf.publish_compass = True
        conf.compass_route_surface = False
        conf.raw_lidar.frame_id = 'test_roof'
        conf.raw_lidar.channel = '/carla/parity/roof'
        conf.traffic_walkers = 4
        conf.control_timeout_s = .25
    else:
        conf.rig_file = 'modules/carla_cosim/conf/rig_flowad.pb.txt'
        conf.no_rendering_mode = False
        conf.dreamview_hd = True
        conf.camera_period_s = .1
        conf.state_buffer_ticks = 6
        conf.camera_playout_delay_s = .025
        conf.planning_timeout_s = .4
        conf.control_timeout_s = .012
        if case == 'buffered':
            conf.ClearField('driver')  # Python lockstep sensor default is autopilot
            conf.max_sim_s = 4
        else:
            # Select a single front camera with an off-centre crop; the default
            # rig is exercised separately by the full streaming DAG.
            from modules.carla_cosim.carla_cosim_config_pb2 import CameraRigConfig
            rig = text_format.Parse((ROOT/'conf/rig_flowad.pb.txt').read_text(), CameraRigConfig())
            cam = conf.cameras.add()
            cam.CopyFrom(rig.cameras[0])
            cam.crop_x, cam.crop_y = 3, 4


def sensor_readers(conf, case, node, inbox):
    if case == 'stack':
        node.create_reader(conf.standard_planning_channel, ADCTrajectory, inbox.put, 'plan')
        node.create_reader(conf.control_channel, ControlCommand, inbox.put, 'control')
    if case == 'lidar':
        node.create_reader(conf.raw_lidar.channel, PointCloud, inbox.put, 'raw')
    if case in ('buffered', 'hd'):
        node.create_reader('/apollo/sensor/camera/front/image', Image, inbox.put, 'front')
        node.create_reader(conf.preview_channel, Image, inbox.put, 'hd')
        if case == 'buffered':
            node.create_reader('/apollo/sensor/camera/rear/image', Image, inbox.put, 'rear')


def compare_lidar(conf, world, inbox):
    sensors = {s.attributes.get('role_name'): s for s in world.get_actors().filter('sensor.lidar.*')}
    ego = next(a for a in world.get_actors().filter('vehicle.*') if a.attributes.get('role_name') == 'hero')
    assert {'compass_lidar', 'carla_lidar'} <= sensors.keys()
    extent = ego.bounding_box.extent
    decoder = compass_lidar.ScanDecoder(carla.CityObjectLabel, ego.id, (2*extent.x, 2*extent.y))
    scans = Inbox()
    for name, sensor in sensors.items():
        sensor.listen(lambda scan, key=name: scans.put(scan, key))
    try:
        # During a control wait the CARLA snapshot and its published pose
        # identify the offset between CARLA episode frames and Cyber sequence.
        h = inbox.get('pose').header
        h = inbox.get('pose', lambda m: m.header.sequence_num > h.sequence_num).header
        offset = world.get_snapshot().frame - h.sequence_num
        observed = 0
        raw_points = surface_points = boxes = 0
        for _ in range(4):
            scan = scans.get('compass_lidar', lambda s: s.frame > observed, timeout=12)
            observed = scan.frame
            seq = scan.frame - offset
            frame = inbox.get('frame', lambda m: m.localization.header.sequence_num == seq)
            t = frame.localization.header.timestamp_sec
            ref, obstacles = decoder.decode(scan, t, seq)
            # Stationary ego and the same scanner returns: check all current
            # hits in publication order, and acquisition times of retained hits.
            got = frame.drivable_surface
            ns = round(t*1e9)
            current = lambda cloud: [point(p) for p in cloud.point if p.timestamp == ns]
            np.testing.assert_allclose(current(got), current(ref), rtol=0, atol=3e-5)
            if _:
                assert got.width == ref.width
            assert got.header == ref.header and all(p.timestamp <= ns for p in got.point)
            assert len(obstacles.perception_obstacle) == len(frame.obstacles.perception_obstacle)
            for actual, expected in zip(frame.obstacles.perception_obstacle, obstacles.perception_obstacle):
                if _: same_box(actual, expected)
            surface_points += ref.width
            boxes += len(obstacles.perception_obstacle)
            raw = scans.get('carla_lidar', lambda s: s.frame == scan.frame)
            cloud = inbox.get('raw', lambda m: m.header.sequence_num == seq)
            expected = np.frombuffer(raw.raw_data, dtype='<f4').reshape(-1, 4)
            expected = expected[np.isfinite(expected).all(axis=1)]
            assert cloud.frame_id == cloud.header.frame_id == 'test_roof' and cloud.width == len(expected)
            np.testing.assert_array_equal([point(p) for p in cloud.point], expected[:, :3] * [1,-1,1])
            np.testing.assert_array_equal([p.intensity for p in cloud.point], np.rint(np.clip(expected[:,3], 0, 1)*255))
            assert all(p.timestamp == ns for p in cloud.point)
            raw_points += cloud.width
        assert surface_points and raw_points
        return dict(compared_scans=4, raw_points=raw_points, semantic_points=surface_points, semantic_boxes=boxes)
    finally:
        for sensor in sensors.values(): sensor.stop()


def compare_hd(conf, world, inbox, writers):
    cam = next(s for s in world.get_actors().filter('sensor.camera.rgb') if s.attributes.get('role_name') == 'camera_front')
    scans = Inbox()
    cam.listen(lambda scan: scans.put(scan, 'image'))
    try:
        spec = conf.cameras[0]
        preview = SimpleNamespace(channel=conf.preview_channel, width=2*spec.width, height=2*spec.height)
        rig = object.__new__(world_setup.CameraRig)
        rig._crop_bufs, rig._srgb = {}, True
        rig._downsample_sum = np.empty((spec.height, spec.width, 3), dtype=np.uint16)
        # While locked on control, each new localization marks a world tick.
        start = inbox.get('pose').header.sequence_num
        h = inbox.get('pose', lambda m: m.header.sequence_num > start).header
        offset = world.get_snapshot().frame - h.sequence_num
        prior = h.sequence_num
        for _ in range(3):
            hd = inbox.get('hd', lambda m: m.header.sequence_num > prior, timeout=20)
            prior = hd.header.sequence_num
            raw = scans.get('image', lambda m: m.frame == offset + prior)
            frame = inbox.get('front', lambda m: m.header.sequence_num == prior)
            image = np.frombuffer(raw.raw_data, np.uint8).reshape(raw.height, raw.width, 4)
            x, y = 2*spec.crop_x, 2*spec.crop_y
            crop = image[y:y+preview.height, x:x+preview.width, :3]
            assert hd.data == rig._bgr_bytes(preview, crop)
            assert frame.data == rig._bgr_bytes(spec, crop, downsample=True)
            assert hd.header == frame.header and (hd.width, hd.height) == (preview.width, preview.height)
            assert inbox.get('truth', lambda m: m.header.sequence_num == prior).header.timestamp_sec == hd.measurement_time
        return dict(compared_hd_captures=3, compared_bgr_bytes=3*(len(hd.data)+len(frame.data)), crop_xy=[spec.crop_x,spec.crop_y])
    finally:
        cam.stop()


def check_sensors(case, conf, world, inbox, writers, proc):
    pose = inbox.get('pose')
    if case == 'collision':
        ego = next(a for a in world.get_actors().filter('vehicle.*') if a.attributes.get('role_name') == 'hero')
        sensor = next(s for s in world.get_actors().filter('sensor.other.collision') if s.parent.id == ego.id)
        events = Inbox()
        sensor.listen(lambda event: events.put(event, 'contact'))
        dropped = None
        try:
            above = ego.get_transform()
            above.location = above.location + carla.Location(z=4.)
            dropped = world.spawn_actor(world.get_blueprint_library().find('vehicle.ue4.audi.tt'), above)
            dropped.set_target_velocity(carla.Vector3D(z=-4.))
            hit = events.get('contact', lambda e: e.other_actor.id == dropped.id, timeout=12)
            return dict(collision_frame=hit.frame)
        finally:
            sensor.stop()
            if dropped: dropped.destroy()
    if case in ('compass_tm', 'truth_tm', 'stream_tm'):
        writers['control'].write(command(time.time(), throttle=0))
        # TM owns the pedals even during a contradictory full-brake command.
        halt = command(time.time(), throttle=0)
        halt.brake = 100
        writers['control'].write(halt)
        moving = inbox.get('chassis', lambda m: m.speed_mps > .15 and m.throttle_percentage > 1, timeout=12)
        if case == 'compass_tm':
            assert inbox.get('frame').drivable_surface.width
        if case == 'truth_tm': assert inbox.get('obstacles').header.module_name == 'perception_obstacle'
        if case == 'stream_tm': assert abs(time.time()-moving.header.timestamp_sec) < 5 and not inbox.count['clock']
        return dict(traffic_manager_speed=moving.speed_mps, traffic_manager_throttle=moving.throttle_percentage)
    if case == 'stack':
        msg = inbox.get('control',lambda m: m.throttle>1 and m.debug.input_debug.trajectory_header.module_name == 'compass_carla', timeout=35)
        plan_stamp = msg.debug.input_debug.trajectory_header.timestamp_sec
        assert inbox.get('plan',lambda p: p.header.timestamp_sec==plan_stamp and not p.estop.is_estop)
        moving = inbox.get('chassis', lambda m: m.speed_mps > .3 and m.throttle_percentage > 1,timeout=20)
        return dict(matched_plan_stamp=plan_stamp, controller_throttle=msg.throttle, chassis_speed_mps=moving.speed_mps)
    if case in ('left','right','straight'):
        f = inbox.get('frame')
        from yaml import safe_load
        mission = safe_load((REFERENCE_ROOT/'conf/compass_junction.yaml').read_text())[case]
        wp = SimpleNamespace(get_location=lambda: carla.Location(**{k:mission['spawn'][k] for k in ('x','y','z')}))
        reference = compass_surface.DrivableRoute(carla, world, wp, SimpleNamespace(end=SimpleNamespace(**mission['end'])))
        ego = np.array(point(f.localization.pose.position))
        remaining = max(reference.remaining_distance(ego), np.linalg.norm(ego[:2] - reference.goal[:2]))
        np.testing.assert_allclose([(p.x,p.y) for p in f.route_preview], list(reference.preview()), rtol=0, atol=.015)
        assert abs(remaining-f.distance_to_destination_m)<.015 and f.target_speed_mps==3
        return dict(mission=case, distance_to_destination=remaining, preview_points=len(f.route_preview))
    if case == 'lidar': return compare_lidar(conf, world, inbox)
    if case == 'hd': return compare_hd(conf, world, inbox, writers)
    if case == 'buffered':
        first = inbox.get('hd')
        h = inbox.get('rear', lambda m: m.header.sequence_num > first.header.sequence_num).header
        for key in ('front','pose','chassis','hd','truth'):
            assert inbox.get(key, lambda m: m.header.sequence_num == h.sequence_num).header.timestamp_sec == h.timestamp_sec
        assert proc.wait(timeout=15) == 0
        assert inbox.get('chassis', lambda m: m.speed_mps > .1)
        assert inbox.count['pose'] >= 380
        return dict(buffered_ticks=inbox.count['pose'], matched_seq=h.sequence_num)
    if case == 'goal':
        assert proc.wait(timeout=8) == 0
        delta = inbox.get('pose').header.timestamp_sec - conf.time_base_s
        assert conf.startup_hold_s <= delta < 1 and inbox.count['frame']
        return dict(goal_stop_sim_s=delta)
    assert proc.wait(timeout=10) == 0
    ob = inbox.get('obstacles')
    assert ob.header.module_name == 'carla_ground_truth' and ob.perception_obstacle
    assert abs(time.time()-ob.header.timestamp_sec) < 5 and inbox.count['clock'] == 0
    assert inbox.count['lights'] and inbox.count['frame'] == 0
    return dict(stream_truth=len(ob.perception_obstacle), clock_messages=inbox.count['clock'])


@contextmanager
def external_stack(conf, case):
    if case != 'stack':
        yield
        return
    from contextlib import ExitStack
    with tempfile.TemporaryDirectory(prefix='cosim-stack-') as tmp, ExitStack() as cleanup:
        work = Path(tmp)
        profile = ROOT.parents[1]/'profiles/carla_mkz'
        # The control, calibration and vehicle files belong to the same ego.
        # Use absolute paths without changing the workspace's active profile.
        for name, dag_path, flag_path in (
            ('control', Path('/apollo/modules/control/control_component/dag/control.dag'), profile/'modules/control/control_component/conf/control.conf'),
            ('compass', ROOT.parents[1]/'modules/compass/onboard/executor_component/dag/planning_carla.dag', ROOT.parents[1]/'modules/compass/onboard/executor_component/conf/executor_carla.conf'),
        ):
            dag = text_format.Parse(dag_path.read_text(), DagConfig())
            module = dag.module_config[0]
            cfg = (module.components or module.timer_components)[0].config
            text = flag_path.read_text()
            for filename in ('pipeline.pb.txt','calibration_table.pb.txt'):
                rel = 'modules/control/control_component/conf/' + filename
                text = text.replace('/apollo/' + rel, str(profile/rel))
            if name == 'compass':
                cfg.readers[0].channel = conf.compass_frame_channel
                text += f'\n--planning_trajectory_topic_writer={conf.standard_planning_channel}\n'
            else:
                text += (f'\n--localization_topic={conf.localization_channel}\n--control_command_topic={conf.control_channel}\n'
                         f'--planning_trajectory_topic={conf.standard_planning_channel}\n')
            vehicle_file = profile/'modules/common/data/vehicle_param.pb.txt'
            text += f'--vehicle_config_path={vehicle_file}\n'
            cfg.flag_file_path = str(work/(name+'.conf'))
            Path(cfg.flag_file_path).write_text(text)
            path = work/(name+'.dag')
            path.write_text(text_format.MessageToString(dag))
            log = cleanup.enter_context((work/(name+'.log')).open('w+'))
            env = dict(os.environ, GLOG_log_dir=tmp, APOLLO_CONF_PATH=f'{ROOT.parents[1]}:' + os.environ['APOLLO_CONF_PATH'])
            proc = subprocess.Popen(['mainboard', '-d', str(path), '-p', 'parity_'+name], cwd=ROOT.parents[1], env=env, stdout=log, stderr=log)
            def stop(p, log_file):
                if p.poll() is None: p.send_signal(signal.SIGINT)
                try: p.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    p.kill(); p.wait(); raise
                if p.returncode != 0:
                    log_file.seek(0); raise AssertionError(log_file.read()[-2000:])
            cleanup.callback(stop,proc,log)
        yield


def run(args):
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(8)
    world = client.get_world()
    conf = text_format.Parse((ROOT/'conf/common.pb.txt').read_text(), Config())
    conf.port, conf.traffic_manager_port = args.port, args.tm_port
    conf.fixed_delta_s = .01
    conf.max_substeps = 12
    conf.planning_period_s = conf.fixed_delta_s
    conf.ego_settle_brake_s = 1
    conf.control_timeout_s = .55
    conf.planning_timeout_s = 1.4
    conf.startup_hold_s = 0
    conf.truth_radius_m = 1000
    conf.time_base_s = 1600000234.
    conf.driver = Config.APOLLO
    conf.mode = 'compass' if args.case == 'compass' else 'truth'
    conf.traffic_vehicles, conf.traffic_walkers = 4, 2
    conf.no_rendering_mode = True
    if args.case == 'truth':
        conf.planning_period_s = 2 * conf.fixed_delta_s
        conf.relay_planning_command = True
        conf.routing_retry_s = .12
        conf.route_end_enabled = True
        conf.route_end_x_m, conf.route_end_y_m, conf.route_end_heading_rad = 8, 12, .7
        conf.route_target_speed_mps = 4.5
    if args.case == 'invalid':
        conf.planning_period_s = .075
        with mainboard(conf, world, invalid=True) as proc:
            proc.wait(timeout=10)
        return {'invalid_config_rejected': True}
    if args.case not in ('compass','truth'):
        configure_sensors(conf, args.case)
    prefix = '/carla/parity/' + args.case
    conf.localization_channel = prefix + '/pose'
    conf.lane_follow_service = prefix + '/route'
    conf.compass_frame_channel = prefix + '/frame'
    conf.standard_planning_channel = prefix + '/planning'
    conf.control_channel = prefix + '/control'
    cyber.init('carla_parity_observer')
    node = cyber.Node('carla_parity_observer')
    inbox = Inbox()
    for key, channel, cls in (
        ('clock', conf.clock_channel, Clock), ('pose', conf.localization_channel, LocalizationEstimate),
        ('chassis', conf.chassis_channel, Chassis), ('frame', conf.compass_frame_channel, CarlaPlanningFrame),
        ('obstacles', conf.perception_channel, PerceptionObstacles), ('truth', conf.truth_channel, PerceptionObstacles),
        ('lights', conf.traffic_light_channel, TrafficLightDetection), ('relay', conf.routing_response_channel, RoutingResponse),
    ):
        node.create_reader(channel, cls, inbox.put, key)
    writers = {key: node.create_writer(ch, cls) for key, ch, cls in (
        ('plan', conf.standard_planning_channel, ADCTrajectory), ('control', conf.control_channel, ControlCommand),
        ('route', conf.planning_command_channel, PlanningCommand))}
    if args.case == 'truth':
        def accept(req):
            inbox.put(req, 'request')
            return status.CommandStatus(status=status.ERROR if req.command_id == 1 else status.RUNNING)
        node.create_service(conf.lane_follow_service, LaneFollowCommand, status.CommandStatus, accept)
    if args.case not in ('compass','truth'):
        sensor_readers(conf, args.case, node, inbox)
    try:
        with external_stack(conf, args.case), mainboard(conf, world, via_launcher=args.case == 'goal') as proc:
            if args.case == 'compass': result = check_compass(conf, world, inbox, writers)
            elif args.case == 'truth': result = check_truth(conf, world, inbox, writers)
            else: result = check_sensors(args.case, conf, world, inbox, writers, proc)
        return dict(result, world_restored=True, messages=dict(inbox.count))
    finally:
        cyber.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', choices=('compass', 'truth', 'invalid', 'lidar', 'hd', 'buffered', 'stream_truth', 'goal', 'stack', 'left', 'right', 'straight', 'collision', 'compass_tm', 'truth_tm', 'stream_tm'))
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    args = parser.parse_args()
    if not os.getenv('CYBER_DOMAIN_ID') or os.environ['CYBER_DOMAIN_ID'] == '80' or args.port == 2000 or args.tm_port == 8000:
        parser.error('use a separate Cyber domain and disposable RPC/TM ports')
    with tempfile.TemporaryDirectory(prefix='cosim-cyber-') as runtime:
        if args.case not in ('invalid','stream_truth','stream_tm','left','right','straight'):
            source = Path(os.environ.get('CYBER_PATH', '/apollo/cyber'))/'conf'
            dest = Path(runtime)/'conf'
            shutil.copytree(source,dest)
            clock = dest/'cyber.pb.conf'
            clock.write_text(clock.read_text().replace('clock_mode: MODE_CYBER','clock_mode: MODE_MOCK'))
            os.environ['CYBER_PATH'] = runtime
        print(json.dumps(run(args), sort_keys=True), flush=True)
