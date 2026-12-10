"""Exercise the installed C++ DAG on a disposable CARLA server and Cyber domain."""
import argparse
from collections import Counter, defaultdict
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

import carla
from cyber.proto.clock_pb2 import Clock
from cyber.python.cyber_py3 import cyber
from modules.common_msgs.chassis_msgs.chassis_pb2 import Chassis
from modules.common_msgs.control_msgs.control_cmd_pb2 import ControlCommand
from modules.common_msgs.localization_msgs.localization_pb2 import LocalizationEstimate
from modules.common_msgs.perception_msgs.perception_obstacle_pb2 import PerceptionObstacles
from modules.common_msgs.planning_msgs.planning_pb2 import ADCTrajectory
from modules.common_msgs.sensor_msgs.pointcloud_pb2 import PointCloud
from modules.common_msgs.sensor_msgs.sensor_image_pb2 import Image
from modules.common_msgs.transform_msgs.transform_pb2 import TransformStampeds
from modules.carla_cosim.carla_planning_frame_pb2 import CarlaPlanningFrame

ROOT = Path(__file__).resolve().parents[1]
CAMERAS = ('front', 'right_front', 'left_front', 'rear', 'left_rear', 'right_rear', 'chase')


def run(args):
    domain = os.environ.get('CYBER_DOMAIN_ID')
    if not domain or domain == '80' or args.port == 2000 or args.tm_port == 8000:
        raise SystemExit('Select a dedicated Cyber domain and disposable RPC/TM ports for this driving test')
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(60.)
    world = client.get_world()
    if not world.get_map().name.endswith('/Town10HD_Opt'):
        world = client.load_world('Town10HD_Opt')
    before = world.get_settings()
    actors = lambda: {a.id for a in world.get_actors() if a.type_id.split('.')[0] in {'vehicle', 'walker', 'sensor', 'controller'}}
    original = actors()
    if original:
        raise SystemExit('Disposable server already has actors')
    counts, stamps, info, errors = Counter(), defaultdict(dict), {}, []
    lock = threading.RLock()
    cyber.init()
    node = cyber.Node('cosim_acceptance_' + str(os.getpid()))

    def observe(msg, key):
        with lock:
            counts[key] += 1
            if key == 'clock':
                errors.append('STREAM unexpectedly published a simulated clock')
                return
            header = msg.localization.header if key == 'frame' else msg.header
            stamps[key][header.sequence_num] = header.timestamp_sec
            try:
                if key in CAMERAS:
                    size = (800, 450) if key == 'chase' else (704, 396)
                    assert (msg.width, msg.height) == size and msg.encoding == 'bgr8'
                    assert len(msg.data) == msg.step * msg.height and msg.step == msg.width * 3
                    assert msg.header.frame_id == msg.frame_id and msg.measurement_time == header.timestamp_sec
                    assert abs(header.camera_timestamp / 1e9 - msg.measurement_time) < 1e-6
                    sample = msg.data[::613]
                    if max(sample) > min(sample):
                        info[key] = list(size)
                elif key in ('lidar', 'road', 'local_map') and msg.point:
                    assert msg.width == len(msg.point) and msg.measurement_time == header.timestamp_sec
                    info[key] = len(msg.point)
                elif key == 'frame':
                    assert msg.drivable_surface.header.module_name == 'carla_semantic_lidar'
                    assert msg.chassis.header.timestamp_sec == header.timestamp_sec
                    assert msg.obstacles.header.timestamp_sec == msg.drivable_surface.measurement_time == header.timestamp_sec
                    if msg.drivable_surface.point and msg.route_preview:
                        info[key] = len(msg.drivable_surface.point)
                elif key == 'tf' and {t.child_frame_id for t in msg.transforms} >= {'localization', 'carla_lidar'}:
                    info[key] = True
                elif key in ('plan', 'drive') and msg.header.module_name == 'compass_carla':
                    if not msg.estop.is_estop and len(msg.trajectory_point) >= 2:
                        info[key] = len(msg.trajectory_point)
                    elif msg.estop.is_estop:
                        info['last_estop'] = msg.estop.reason
                elif key == 'pose':
                    p = msg.pose
                    assert math.isfinite(p.heading) and abs(time.time() - header.timestamp_sec) < 10
                    q = p.orientation
                    assert abs(q.qw*q.qw + q.qx*q.qx + q.qy*q.qy + q.qz*q.qz - 1) < .001
                elif key == 'chassis':
                    info['pedals'] = [msg.throttle_percentage, msg.brake_percentage, msg.steering_percentage]
                    info['max_speed_mps'] = max(info.get('max_speed_mps', 0.), msg.speed_mps)
                elif key == 'truth':
                    assert header.module_name == 'carla_ground_truth'
            except Exception as error:
                if not errors:
                    errors.append(f'invalid payload on {key}: {type(error).__name__}: {error}')

    for key in CAMERAS:
        node.create_reader(f'/apollo/sensor/camera/{key}/image', Image, observe, key)
    for key, channel, kind in (
        ('clock', '/clock', Clock), ('truth', '/carla/ground_truth/obstacles', PerceptionObstacles),
        ('lidar', '/apollo/sensor/lidar/carla/PointCloud2', PointCloud),
        ('road', '/apollo/sensor/lidar/traversable_cloud_map', PointCloud),
        ('local_map', '/apollo/sensor/lidar/local_map', PointCloud),
        ('pose', '/apollo/localization/pose', LocalizationEstimate), ('tf', '/tf', TransformStampeds),
        ('chassis', '/apollo/canbus/chassis', Chassis), ('frame', '/carla/compass/planning_frame', CarlaPlanningFrame),
        ('plan', '/apollo/planning', ADCTrajectory), ('drive', '/carla/compass/drive_trajectory', ADCTrajectory),
    ):
        node.create_reader(channel, kind, observe, key)
    writer = node.create_writer('/apollo/control', ControlCommand)
    env = dict(os.environ, CARLA_HOST='127.0.0.1', CARLA_PORT=str(args.port), CARLA_TM_PORT=str(args.tm_port))
    report = {'rpc_port': args.port, 'tm_port': args.tm_port, 'cyber_domain': domain}
    proc = subprocess.Popen([ROOT / 'scripts/start_mainboard.sh'], env=env)

    def wait_for(label, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with lock:
                if errors:
                    raise AssertionError(errors[0])
                if proc.poll() is not None:
                    raise RuntimeError(f'mainboard exited with {proc.returncode}')
                if predicate():
                    return
            time.sleep(.05)
        raise AssertionError(f'timed out waiting for {label}: {dict(counts)}, {info}')

    try:
        required = set(CAMERAS) | {'lidar', 'road', 'local_map', 'tf', 'frame', 'plan', 'drive'}
        wait_for('sensor payloads and Compass motion', lambda: required <= info.keys() and info.get('max_speed_mps', 0) > .15, args.timeout)
        def joined():
            keys = [*CAMERAS[:-1], 'pose', 'chassis', 'truth']
            return set.intersection(*(set(stamps[k].items()) for k in keys))
        wait_for('six images with matching pose and chassis', lambda: len(joined()) >= 3, 15.)
        with lock:
            report['synchronized_rig_captures'] = len(joined())
            for key in ('lidar', 'chase', 'frame'):
                assert set(stamps[key].items()) & set(stamps['pose'].items()), f'{key} not joined with a capture pose'
            report['compass_speed_mps_before_control'] = info['max_speed_mps']
        ego = next(a for a in world.get_actors().filter('vehicle.*') if a.attributes.get('role_name') == 'hero')
        report['walkers'] = len(world.get_actors().filter('walker.pedestrian.*'))
        report['vehicles'] = len(world.get_actors().filter('vehicle.*'))
        assert report['walkers'] and report['vehicles'] > 1
        with lock:
            latest_timestamp = max(stamps['pose'].values())
        cmd = ControlCommand(throttle=32, steering_target=12, gear_location=Chassis.GEAR_DRIVE)
        cmd.header.timestamp_sec = latest_timestamp + 0.01
        writer.write(cmd)
        wait_for('Apollo throttle and steering on chassis', lambda: abs(info['pedals'][0]-32) < 1 and abs(info['pedals'][2]-12) < 1, 2.8)
        applied = ego.get_control()
        assert abs(applied.throttle-.32) < .01 and abs(applied.steer+.12) < .01
        report['carla_applied'] = {'throttle': applied.throttle, 'steer': applied.steer}
        wait_for('expired control applies brake', lambda: info['pedals'][1] > 99 and info['pedals'][0] == 0, 6.)
        # An already expired packet must not reacquire the throttle, even on arrival.
        with lock:
            latest_timestamp = max(stamps['pose'].values())
        cmd.header.timestamp_sec = latest_timestamp - 30.0
        writer.write(cmd)
        time.sleep(.4)
        applied = ego.get_control()
        assert applied.brake > .99 and applied.throttle == 0
        report['expired_command_brake'] = applied.brake
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        try:
            report['mainboard_exit'] = proc.wait(timeout=40)
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
            cyber.shutdown()
        after = world.get_settings()
        report['world_restored'] = str(before) == str(after)
        report['actors_restored'] = actors() == original
        report.update(messages=dict(counts), payloads=info)
        print(json.dumps(report, ensure_ascii=False), flush=True)
    assert report['mainboard_exit'] == 0 and report['actors_restored'] and report['world_restored']


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--timeout', type=float, default=90.)
    run(parser.parse_args())
