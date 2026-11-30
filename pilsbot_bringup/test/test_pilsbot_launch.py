# What pilsbot.launch.py starts for hardware:=real and hardware:=gazebo.
# The launch description is expanded without starting anything: the included
# launch files are identified by their package, not loaded.
import importlib.util
from pathlib import Path
import re

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import LogInfo, OpaqueFunction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch.utilities.type_utils import perform_typed_substitution
from launch_ros.actions import Node
import launch_ros.substitutions.find_package
from launch_ros.utilities import evaluate_parameters
import pytest
import yaml

PACKAGE_DIR = Path(__file__).resolve().parents[1]
LAUNCH_FILE = PACKAGE_DIR / 'launch' / 'pilsbot.launch.py'


def expand(**arguments):
    """Declare the arguments and run the OpaqueFunctions, like `ros2 launch` does."""
    spec = importlib.util.spec_from_file_location('pilsbot_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    context = LaunchContext()
    context.launch_configurations.update(arguments)
    pending = list(module.generate_launch_description().entities)
    actions = []
    while pending:
        entity = pending.pop(0)
        if entity.condition is not None and not entity.condition.evaluate(context):
            continue
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(context)  # applies the default and checks the choices
        elif isinstance(entity, OpaqueFunction):
            pending[:0] = entity.visit(context) or []
        else:
            actions.append(entity)
    return context, actions


def evaluate(context, substitutions):
    return perform_substitutions(context, normalize_to_list_of_substitutions(substitutions))


def includes(context, actions):
    """{package of the included launch file: {argument: value}} of what is started."""
    started = {}
    for include in actions:
        if isinstance(include, IncludeLaunchDescription):
            location = include.launch_description_source.location
            # Humble's launch prints an unresolved substitution path as
            # "...FindPackageShare(pkg='<name>')..."; no public accessor.
            [package] = re.findall(r"FindPackageShare\(pkg='([^']+)'\)", location)
            started[package] = {evaluate(context, key): evaluate(context, value)
                                for key, value in include.launch_arguments}
    return started


def foxglove_parameters(context, actions):
    # Node._Node__parameters: Humble's launch_ros has no public accessor.
    [bridge] = nodes(actions, 'foxglove_bridge')
    merged = {}
    for entry in evaluate_parameters(context, bridge._Node__parameters):
        merged.update(entry)
    return merged


def log_messages(context, actions):
    return [evaluate(context, a.msg) for a in actions if isinstance(a, LogInfo)]


def nodes(actions, executable):
    return [a for a in actions if isinstance(a, Node) and a.node_executable == executable]


def flatten(parameters, prefix=''):
    """Flatten {'a': {'b': 1}} to {'a.b': 1}, as rclcpp reads a parameter file."""
    flat = {}
    for key, value in parameters.items():
        if isinstance(value, dict):
            flat.update(flatten(value, f'{prefix}{key}.'))
        else:
            flat[f'{prefix}{key}'] = value
    return flat


@pytest.fixture
def bringup_share(monkeypatch):
    """FindPackageShare('pilsbot_bringup') finds this source tree, installed or not."""
    find_package = launch_ros.substitutions.find_package
    installed = find_package.get_package_share_directory

    def share(package):
        return str(PACKAGE_DIR) if package == 'pilsbot_bringup' else installed(package)
    monkeypatch.setattr(find_package, 'get_package_share_directory', share)


def node_parameters(context, node):
    """Merge what the node gets: its parameter files, then its dictionaries."""
    name = evaluate(context, node._Node__node_name)
    merged = {}
    for entry in evaluate_parameters(context, node._Node__parameters):
        if isinstance(entry, Path):
            content = yaml.safe_load(entry.read_text())
            assert set(content) == {name}, 'the parameter file must be for this node'
            merged.update(flatten(content[name]['ros__parameters']))
        else:
            merged.update(entry)
    return merged


def remappings(context, node):
    return [(evaluate(context, source), evaluate(context, target))
            for source, target in node._Node__remappings]


# --- hardware:=real (the robot) ----------------------------------------------

def test_real_is_the_default_and_starts_driver_gnss_and_lighting():
    context, actions = expand()

    started = includes(context, actions)
    assert set(started) == {'pilsbot_driver', 'pilsbot_gnss_receiver', 'pilsbot_indicators'}
    assert started['pilsbot_driver']['hardware'] == 'real'
    assert started['pilsbot_driver']['use_sim_time'] == 'false'
    assert started['pilsbot_driver']['cameras'] == 'true'


def test_real_runs_foxglove_on_wall_time():
    context, actions = expand()

    assert foxglove_parameters(context, actions)['use_sim_time'] is False


def test_real_without_lights_still_starts_gnss():
    context, actions = expand(withLights='false')

    assert set(includes(context, actions)) == {'pilsbot_driver', 'pilsbot_gnss_receiver'}


def test_real_without_lights_still_starts_the_imu_driver():
    _, actions = expand(withLights='false')

    assert len(nodes(actions, 'bno08x_driver')) == 1


# The BNO085 IMU (bno08x_driver from the fork pilsbot/bno08x_ros2_driver,
# agreed parameters: pilsbot_bringup#19).

def test_real_starts_the_imu_driver_with_respawn_like_the_gnss_driver():
    context, actions = expand()

    [imu] = nodes(actions, 'bno08x_driver')
    assert imu.node_package == 'bno08x_driver'
    assert evaluate(context, imu._Node__node_name) == 'bno08x_driver'
    assert perform_typed_substitution(context, imu._ExecuteLocal__respawn, bool) is True
    assert imu._ExecuteLocal__respawn_delay == 5.0


def test_real_imu_driver_publishes_imu_data():
    context, actions = expand()

    [imu] = nodes(actions, 'bno08x_driver')
    # The driver publishes on the absolute topic /imu.
    assert remappings(context, imu) == [('/imu', '/imu/data')]


def test_real_imu_driver_parameters(bringup_share):
    context, actions = expand()

    [imu] = nodes(actions, 'bno08x_driver')
    parameters = node_parameters(context, imu)
    assert {k: v for k, v in parameters.items() if 'covariance' not in k} == {
        'frame_id': 'imu_link',
        'i2c.enabled': True,
        'i2c.bus': '/dev/i2c-1',
        'i2c.address': '0x4A',  # a string: the driver declares it as one
        'publish.imu.enabled': True,
        'publish.imu.rate': 100,
        'publish.imu.orientation_report': 'game_rotation_vector',
        'publish.magnetic_field.enabled': False,
    }


def diagonal(x, y, z):
    return [x, 0.0, 0.0,
            0.0, y, 0.0,
            0.0, 0.0, z]


def test_real_imu_driver_covariances(bringup_share):
    context, actions = expand()

    [imu] = nodes(actions, 'bno08x_driver')
    parameters = node_parameters(context, imu)
    assert parameters['publish.imu.orientation_covariance'] == diagonal(1.90e-3, 1.90e-3, 9.87)
    assert parameters['publish.imu.gyrometer_covariance'] == diagonal(2.93e-3, 2.93e-3, 2.93e-3)
    assert parameters['publish.imu.linear_covariance'] == diagonal(0.09, 0.09, 0.09)


def test_real_imu_covariances_are_float_lists(bringup_share):
    # The driver stops at start-up on an integer element (not a double[9]).
    context, actions = expand()

    [imu] = nodes(actions, 'bno08x_driver')
    for name, value in node_parameters(context, imu).items():
        if 'covariance' in name:
            assert all(type(element) is float for element in value), name


def test_real_says_nothing_about_the_simulation():
    context, actions = expand()

    assert not any('gazebo' in m for m in log_messages(context, actions))


# --- hardware:=gazebo (simulation) -------------------------------------------

@pytest.mark.parametrize('with_lights', ['true', 'false'])
def test_gazebo_starts_no_gnss_and_no_lighting(with_lights):
    context, actions = expand(hardware='gazebo', use_sim_time='true', withLights=with_lights)

    assert set(includes(context, actions)) == {'pilsbot_driver'}


def test_gazebo_starts_no_imu_driver():
    _, actions = expand(hardware='gazebo', use_sim_time='true')

    assert nodes(actions, 'bno08x_driver') == []


def test_gazebo_says_why_gnss_imu_and_lighting_are_missing():
    context, actions = expand(hardware='gazebo', use_sim_time='true')

    [message] = log_messages(context, actions)
    assert 'hardware:=gazebo' in message
    assert 'GNSS' in message and 'IMU' in message and 'lighting' in message


def test_hardware_use_sim_time_and_cameras_reach_the_driver():
    context, actions = expand(
        hardware='gazebo', use_sim_time='true', robot_profile='p', cameras='false')

    assert includes(context, actions)['pilsbot_driver'] == {
        'robot_profile': 'p', 'hardware': 'gazebo', 'use_sim_time': 'true',
        'cameras': 'false'}


def test_gazebo_passes_cameras_true_to_the_driver_by_default():
    context, actions = expand(hardware='gazebo', use_sim_time='true')

    assert includes(context, actions)['pilsbot_driver']['cameras'] == 'true'


@pytest.mark.parametrize('use_sim_time, expected', [('true', True), ('false', False)])
def test_foxglove_gets_use_sim_time(use_sim_time, expected):
    context, actions = expand(hardware='gazebo', use_sim_time=use_sim_time)

    assert foxglove_parameters(context, actions)['use_sim_time'] is expected


def test_foxglove_off_starts_no_bridge():
    _, actions = expand(hardware='gazebo', use_sim_time='true', foxglove='false')

    assert not any(isinstance(a, Node) for a in actions)


# --- invalid arguments --------------------------------------------------------

@pytest.mark.parametrize('value', ['', 'fake', 'kinematic'])
def test_an_unknown_hardware_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='"hardware"'):
        expand(hardware=value)


def test_an_unknown_use_sim_time_fails_the_launch():
    with pytest.raises(RuntimeError, match='"use_sim_time"'):
        expand(use_sim_time='yes')


@pytest.mark.parametrize('value', ['', 'off', 'False'])
def test_an_unknown_cameras_fails_the_launch(value):
    with pytest.raises(RuntimeError, match='"cameras"'):
        expand(cameras=value)
