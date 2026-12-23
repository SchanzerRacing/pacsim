"""Check startup validation and shutdown while the simulation clock is paused."""

from pathlib import Path
import signal
import subprocess
import time
from uuid import uuid4

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from pacsim.srv import ClockTriggerRelative
import pytest
import rclpy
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
    for name in ['/clock', '/pacsim/clock_trigger/relative', '/pacsim/finish_signal']:
        args.extend(['-r', f'{name}:={prefix}{name}'])

    return args


@pytest.mark.parametrize('name,value', [
    ('discipline', 'autocros'),
    ('random_seed', '2147483648'),
    ('realtime_ratio', '0.0'),
    ('realtime_ratio', '-1.0'),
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
        finish = node.create_client(Empty, prefix + '/pacsim/finish_signal')
        assert clock.wait_for_service(timeout_sec=10)
        assert finish.wait_for_service(timeout_sec=10)

        def advance(runtime_ns=0):
            request = ClockTriggerRelative.Request()
            request.runtime.nanosec = runtime_ns
            future = clock.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=3)
            assert future.done()
            stamp = future.result().stop_time
            return stamp.sec * 1_000_000_000 + stamp.nanosec

        stopped_at = advance()
        time.sleep(0.1)
        assert advance() == stopped_at

        # Resume for 20 ms, then verify the timer stopped at the requested step.
        target = advance(20_000_000)
        assert abs(target - stopped_at - 20_000_000) <= 1
        time.sleep(0.3)
        resumed_at = advance()
        assert target - 1 <= resumed_at <= target + 1_000_001
        time.sleep(0.1)
        assert advance() == resumed_at
        if stop_method == 'finish':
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
