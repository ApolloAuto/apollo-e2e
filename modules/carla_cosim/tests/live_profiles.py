"""Check the installed DAGs' actual Cyber endpoints, payloads and CARLA sensors."""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import carla
from cyber.python.cyber_py3 import cyber
from cyber.proto.clock_pb2 import Clock
from cyber.proto.dag_conf_pb2 import DagConfig
from google.protobuf import text_format
from modules.common_msgs.chassis_msgs.chassis_pb2 import Chassis
from modules.common_msgs.localization_msgs.localization_pb2 import LocalizationEstimate
from modules.common_msgs.perception_msgs.perception_obstacle_pb2 import PerceptionObstacles
from modules.common_msgs.perception_msgs.traffic_light_detection_pb2 import TrafficLightDetection
from modules.common_msgs.planning_msgs.planning_command_pb2 import PlanningCommand
from modules.common_msgs.routing_msgs.routing_pb2 import RoutingResponse
from modules.common_msgs.sensor_msgs.pointcloud_pb2 import PointCloud
from modules.common_msgs.sensor_msgs.sensor_image_pb2 import Image
from modules.common_msgs.transform_msgs.transform_pb2 import TransformStampeds
from modules.compass.onboard.executor_component.carla_planning_frame_pb2 import CarlaPlanningFrame

PACKAGE = Path('modules/carla_cosim')
NODE = 'carla_cosim_cpp'
CAMERAS = {'front', 'left_front', 'right_front', 'rear', 'left_rear', 'right_rear'}
STATE = {'pose', 'chassis', 'tf'}
SENSORS = CAMERAS | {'chase', 'raw'}
TOPICS = {
    'pose': ('/apollo/localization/pose', LocalizationEstimate), 'chassis': ('/apollo/canbus/chassis', Chassis),
    'tf': ('/tf', TransformStampeds), 'clock': ('/clock', Clock),
    'obstacles': ('/apollo/perception/obstacles', PerceptionObstacles),
    'truth': ('/carla/ground_truth/obstacles', PerceptionObstacles),
    'lights': ('/apollo/perception/traffic_light', TrafficLightDetection),
    'frame': ('/carla/compass/planning_frame', CarlaPlanningFrame),
    'road': ('/apollo/sensor/lidar/traversable_cloud_map', PointCloud),
    'raw': ('/apollo/sensor/lidar/carla/PointCloud2', PointCloud),
    'route': ('/apollo/routing_response', RoutingResponse),
    'renamed': ('/carla/test/road', PointCloud),
    'hd': ('/carla/dreamview/front/image', Image),
    **{k: (f'/apollo/sensor/camera/{k}/image', Image) for k in CAMERAS | {'chase'}},
}
CONTROL, COMMAND = '/apollo/control', '/apollo/planning/command'
PLAN, DRIVE = '/apollo/planning', '/carla/compass/drive_trajectory'
CASES = {
    'sensor': (STATE | SENSORS, {CONTROL}),
    'obstacle': (STATE | {'obstacles', 'lights'}, {CONTROL}),
    'carla_cosim_compass': (STATE | SENSORS | {'frame', 'road', 'truth', 'route'}, {CONTROL, DRIVE, COMMAND}),
    'obstacle_lockstep': (STATE | {'clock', 'obstacles', 'lights', 'route'}, {CONTROL, PLAN, COMMAND}),
    'compass_lockstep': (STATE | {'clock', 'frame', 'lights'}, {CONTROL, PLAN}),
    'front_only': ({'front'}, set()),
    'road_only': ({'renamed'}, set()),
}
OVERRIDES = {
    'front_only': 'enabled_cameras: "camera_front"\n',
    'road_only': 'publish_cameras: false\npublish_traversable_cloud: true\ntraversable_cloud_channel: "/carla/test/road"\n',
}


def has_payload(key, msg):
    if isinstance(msg, Image):
        return msg.encoding == 'bgr8' and len(msg.data) == msg.step * msg.height > 0
    if isinstance(msg, PointCloud):
        return len(msg.point) > 0
    if isinstance(msg, CarlaPlanningFrame):
        return len(msg.drivable_surface.point) > 0 and len(msg.route_preview) > 0
    if isinstance(msg, PerceptionObstacles):
        return len(msg.perception_obstacle) > 0
    if isinstance(msg, TrafficLightDetection):
        return len(msg.traffic_light) > 0
    if key == 'clock':
        return msg.clock > 0
    if key == 'route':
        return msg.header.module_name == 'profile_test'
    return msg.header.sequence_num > 0


def test_dag(case, temp):
    if case not in OVERRIDES:
        return PACKAGE / 'dag' / (case + '.dag')
    # Exercise a user override of a shipped profile, including its inherited common defaults.
    conf = temp / 'selected.pb.txt'
    conf.write_text('base_config_file: "modules/carla_cosim/conf/sensor.pb.txt"\n'
                    'publish_localization: false\npublish_chassis: false\npublish_tf: false\n'
                    'publish_raw_lidar: false\npublish_chase_camera: false\nsubscribe_control: false\n'
                    + OVERRIDES[case])
    installed = Path(os.environ['APOLLO_DISTRIBUTION_HOME']) / 'share' / PACKAGE
    dag = text_format.Parse((installed/'dag/sensor.dag').read_text(), DagConfig())
    dag.module_config[0].components[0].config.config_file_path = str(conf)
    path = temp / 'selected.dag'
    path.write_text(text_format.MessageToString(dag))
    return path


def check_invalid_configs(temp):
    installed = Path(os.environ['APOLLO_DISTRIBUTION_HOME']) / 'share' / PACKAGE
    dag = text_format.Parse((installed/'dag/sensor.dag').read_text(), DagConfig())
    conf, dag_path = temp/'invalid.pb.txt', temp/'invalid.dag'
    dag.module_config[0].components[0].config.config_file_path = str(conf)
    dag_path.write_text(text_format.MessageToString(dag))
    sensor = 'base_config_file: "modules/carla_cosim/conf/sensor.pb.txt"\n'
    for text, reason in (
        ('base_config_file: "invalid.pb.txt"', 'base_config_file cycle'),
        ('base_config_file: "absent.pb.txt"', 'cannot locate absent.pb.txt'),
        (sensor + 'enabled_cameras: "typo"', 'unknown enabled_cameras: typo'),
        (sensor + 'chassis_channel: "/tf"', 'empty or reused: /tf'),
    ):
        conf.write_text(text)
        result = subprocess.run(['mainboard', '-d', str(dag_path), '-p', 'invalid_profile'],
                                cwd=temp, env=dict(os.environ, GLOG_alsologtostderr='1'),
                                capture_output=True, text=True, errors='replace', timeout=15)
        assert result.returncode != 0 and reason in result.stderr, (reason, result.stderr[-1800:])
    return dict(invalid_configs_rejected=4)


def run(case, port, tm_port, temp):
    client = carla.Client('127.0.0.1', port)
    client.set_timeout(12)
    world = client.get_world()
    actors = lambda: [a for a in world.get_actors() if a.type_id.startswith(('vehicle.', 'walker.', 'sensor.', 'controller.'))]
    assert not actors(), 'select a disposable world without actors'
    settings = str(world.get_settings())
    expected, readers = CASES[case]
    writers = {TOPICS[key][0] for key in expected}
    counts, valid = Counter(), set()
    cyber.init()
    observer = cyber.Node('profile_probe_' + str(os.getpid()))

    def observe(msg, key):
        counts[key] += 1
        if has_payload(key, msg):
            valid.add(key)

    for key, (channel, kind) in TOPICS.items():
        observer.create_reader(channel, kind, observe, key)
    route = observer.create_writer(COMMAND, PlanningCommand) if 'route' in expected else None
    stimulus = PlanningCommand()
    stimulus.lane_follow_command.header.module_name = 'profile_test'
    env = dict(os.environ, CARLA_HOST='127.0.0.1', CARLA_PORT=str(port), CARLA_TM_PORT=str(tm_port))
    proc = subprocess.Popen(['mainboard', '-d', str(test_dag(case, temp)), '-p', 'carla_profile_' + case],
                            cwd=temp, env=env)
    try:
        deadline = time.monotonic() + 60
        while proc.poll() is None and time.monotonic() < deadline:
            if expected - {'route'} <= valid and route:
                route.write(stimulus)
            if expected <= valid:
                break
            time.sleep(.1)
        assert proc.poll() is None and expected <= valid, f'{case}: missing {expected - valid}, received {dict(counts)}'
        actual_writers = set(cyber.NodeUtils.get_writersofnode(NODE, 0))
        actual_readers = set(cyber.NodeUtils.get_readersofnode(NODE, 0))
        assert actual_writers == writers, (actual_writers - writers, writers - actual_writers)
        assert actual_readers == readers, (actual_readers - readers, readers - actual_readers)
        assert not (counts.keys() - expected), f'disabled channels emitted {counts.keys() - expected}'
        sensors = [actor for actor in actors() if actor.type_id.startswith('sensor.')]
        camera_roles = {a.attributes['role_name'] for a in sensors if a.type_id == 'sensor.camera.rgb'}
        assert camera_roles == {'camera_' + k for k in expected & (CAMERAS | {'chase'})}, camera_roles
        lidars = {a.type_id for a in sensors if a.type_id.startswith('sensor.lidar')}
        assert ('sensor.lidar.ray_cast' in lidars) == ('raw' in expected)
        assert ('sensor.lidar.ray_cast_semantic' in lidars) == bool({'road', 'renamed'} & expected)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=25)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            raise
        finally:
            cyber.shutdown()
    assert proc.returncode == 0 and str(world.get_settings()) == settings and not actors()
    return dict(profile=case, writers=sorted(actual_writers), readers=sorted(actual_readers),
                camera_actors=sorted(camera_roles), messages=dict(counts), world_restored=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', choices=[*CASES, 'invalid_profiles'])
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    args = parser.parse_args()
    if os.environ.get('CYBER_DOMAIN_ID', '80') == '80' or args.port == 2000 or args.tm_port == 8000:
        parser.error('use a disposable server and separate Cyber domain')
    with tempfile.TemporaryDirectory(prefix='carla-profile-') as tmp:
        result = (check_invalid_configs(Path(tmp)) if args.case == 'invalid_profiles'
                  else run(args.case, args.port, args.tm_port, Path(tmp)))
        print(json.dumps(result), flush=True)
