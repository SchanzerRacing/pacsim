"""Check startup validation and shutdown while the simulation clock is paused."""

from pathlib import Path
import signal
import subprocess
import time
from uuid import uuid4

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from pacsim.msg import FrontSteering
from pacsim.srv import ClockTriggerAbsolute, ClockTriggerRelative
import pytest
import rclpy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_srvs.srv import Empty


def simulation_args(tmp_path, prefix, **overrides):
    executable = Path(get_package_prefix('pacsim')) / 'lib/pacsim/pacsim_node'
    share = Path(get_package_share_directory('pacsim'))
    params = {
        'track_name': share / 'tracks/FSE23.yaml',
        'grip_map_path': share / 'tracks/gripMap.yaml',
        'track_frame': 'map',
        'report_file_dir': tmp_path,
        'main_config_path': share / 'config/mainConfig.yaml',
        'perception_config_path': share / 'config/perception.yaml',
        'sensors_config_path': share / 'config/sensors.yaml',
        'vehicle_model_config_path': share / 'config/vehicleModel.yaml',
        'discipline': 'autocross',
    }
    params.update(overrides)
    args = [str(executable), '--ros-args']
    for key, value in params.items():
        args.extend(['-p', f'{key}:={value}'])
    # Keep test traffic away from running simulators, including TF and vehicle commands.
    args.extend(['-r', f'__ns:={prefix}'])
    for name in [
        '/clock', '/tf', '/tf_static', '/joint_states', '/pacsim/finish_signal',
        '/pacsim/clock_trigger/absolute', '/pacsim/clock_trigger/relative',
        '/pacsim/steering_setpoint', '/pacsim/front_steering_setpoint',
        '/pacsim/torques_min', '/pacsim/torques_max',
        '/pacsim/wheelspeed_setpoints', '/pacsim/powerground_setpoint',
        '/pacsim/velocity', '/pacsim/wheelspeeds', '/pacsim/torques',
        '/pacsim/track/landmarks', '/pacsim/track/visualization',
        '/pacsim/steeringFront', '/pacsim/steeringRear', '/pacsim/ts/voltage',
        '/pacsim/ts/current', '/pacsim/imu/cog_imu', '/pacsim/gnss/gnss_front',
    ]:
        args.extend(['-r', f'{name}:={prefix}{name}'])

    for sensor in ['livox_front', 'livox_left2', 'livox_right2']:
        for topic in ['landmarks', 'visualization']:
            name = f'/pacsim/perception/{sensor}/{topic}'
            args.extend(['-r', f'{name}:={prefix}{name}'])
    return args


@pytest.mark.parametrize('name,value', [
    ('discipline', 'autocros'),
    ('random_seed', '2147483648'),
    ('realtime_ratio', '0.0'),
    ('realtime_ratio', '-1.0'),
    ('realtime_ratio', '1.0e+12'),
    ('track_name', "''"),
])
def test_invalid_parameters(tmp_path, name, value):
    args = simulation_args(tmp_path, '/test_' + uuid4().hex, **{name: value})
    result = subprocess.run(args, capture_output=True, text=True, timeout=5)
    assert result.returncode == 1
    assert name in result.stderr
    assert not list(tmp_path.glob('report-*.yaml'))


@pytest.mark.parametrize('stop_method', ['finish', 'interrupt'])
def test_paused_shutdown(tmp_path, stop_method):
    prefix = '/test_' + uuid4().hex
    report_dir = tmp_path / "reports" / "pacsim"
    seed = 42 if stop_method == 'finish' else 0
    args = simulation_args(report_dir, prefix, **({'random_seed': seed} if seed else {}))
    rclpy.init()
    node = rclpy.create_node('pacsim_shutdown_test')
    process = subprocess.Popen(args)
    try:
        clock = node.create_client(ClockTriggerRelative, prefix + '/pacsim/clock_trigger/relative')
        absolute = node.create_client(ClockTriggerAbsolute, prefix + '/pacsim/clock_trigger/absolute')
        ticks = []
        node.create_subscription(
            Clock, prefix + '/clock',
            lambda msg: ticks.append(msg.clock.sec * 1_000_000_000 + msg.clock.nanosec), 100)
        finish = node.create_client(Empty, prefix + '/pacsim/finish_signal')
        assert clock.wait_for_service(timeout_sec=10)
        assert absolute.wait_for_service(timeout_sec=10)
        assert finish.wait_for_service(timeout_sec=10)

        def advance(runtime_ns=0):
            request = ClockTriggerRelative.Request()
            request.runtime.nanosec = runtime_ns
            future = clock.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=3)
            assert future.done()
            stamp = future.result().stop_time
            return stamp.sec * 1_000_000_000 + stamp.nanosec

        def wait_until_paused_at(target):
            deadline = time.monotonic() + 3
            while (not ticks or ticks[-1] < target - 1_000_000) and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            assert ticks[-1] == target - 1_000_000
            assert advance() == target

        def stop_at(target):
            request = ClockTriggerAbsolute.Request()
            request.stop_time.sec, request.stop_time.nanosec = divmod(target, 1_000_000_000)
            future = absolute.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=3)
            assert future.done()
            return future.result().already_past

        deadline = time.monotonic() + 5
        while not ticks and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert ticks, "No clock messages received before pausing"

        stopped_at = advance()
        time.sleep(0.1)
        assert advance() == stopped_at

        # Resume for 20 ms, then verify the timer stopped at the requested step.
        target = advance(20_000_000)
        assert target == stopped_at + 20_000_000
        wait_until_paused_at(target)

        assert stop_at(target - 1)
        assert not stop_at(target)
        assert not stop_at(target + 10_000_000)
        wait_until_paused_at(target + 10_000_000)

        if stop_method == 'finish':
            joint_samples = []
            node.create_subscription(
                JointState, prefix + '/joint_states', joint_samples.append, 100)
            steering = node.create_publisher(
                FrontSteering, prefix + '/pacsim/front_steering_setpoint', 1)
            deadline = time.monotonic() + 3
            while steering.get_subscription_count() == 0 and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            assert steering.get_subscription_count() == 1
            steering.publish(FrontSteering(column_angle=1.35, left_angle=0.28, right_angle=0.26))
            wait_until_paused_at(advance(20_000_000))
            assert joint_samples
            assert joint_samples[-1].position[0] == 0.0
            wait_until_paused_at(advance(80_000_000))
            deadline = time.monotonic() + 3
            while joint_samples[-1].position[0] != 0.28 and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            joints = dict(zip(joint_samples[-1].name, joint_samples[-1].position))
            assert joints['FL_steer'] == 0.28
            assert joints['FR_steer'] == 0.26
            assert joints['steering'] == -1.35
            finish.call_async(Empty.Request())
        else:
            process.send_signal(signal.SIGINT)
        assert process.wait(timeout=5) == 0
        report, = report_dir.glob('report-*.yaml')
        assert f'  seed: {seed}' in report.read_text().splitlines()
    finally:
        if process.poll() is None:
            process.kill()
            process.wait()
        node.destroy_node()
        rclpy.shutdown()
