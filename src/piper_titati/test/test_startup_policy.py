"""Check the launch and observer paths without spinning ROS or opening CAN."""

import importlib.util
from pathlib import Path
import struct
import time
from multiprocessing import Array
from types import SimpleNamespace as NS
from unittest.mock import Mock

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import pytest

from piper_titati import feedback_health, piper_end_pose_node


def test_launch_requires_explicit_and_exclusive_hardware_paths(monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    path = Path(__file__).resolve().parents[1] / 'launch' / 'piper.launch.py'
    spec = importlib.util.spec_from_file_location('piper_launch', path)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    monkeypatch.setattr(launch, 'Node', lambda **kwargs: kwargs)

    def select(**overrides):
        context = LaunchContext()
        context.launch_configurations.update(params_file='unused.yaml', **overrides)
        for action in launch.generate_launch_description().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        nodes = launch.select_nodes(context)
        for node in nodes:
            node['parameters'] = [
                {key: value.perform(context) if isinstance(value, LaunchConfiguration) else value
                 for key, value in item.items()} if isinstance(item, dict) else item
                for item in node['parameters']]
        return nodes

    assert select() == []
    assert [node['executable'] for node in select(start_observer='true')] == ['piper_can_observer']
    control, joy = select(start_hardware='true', enable_teleop='true')
    assert control['executable'] == 'piper_end_pose_node'
    parameters = control['parameters'][-1]
    assert parameters['control_enabled'] is True
    assert parameters['auto_enable_on_mode'] is False
    assert str(parameters['control_backend']) == 'mit'
    assert str(parameters['move_j_planner']) == 'direct'
    assert str(parameters['speed_percent']) == '80'
    assert str(parameters['enable_timeout']) == '15.0'
    assert joy['executable'] == 'piper_joy_pose_node'
    selected = select(start_hardware='true', enable_teleop='true',
                      control_backend='move_p', speed_percent='20', enable_timeout='15.0',
                      move_j_planner='ruckig_velocity')
    parameters = selected[0]['parameters'][-1]
    assert str(parameters['control_backend']) == 'move_p'
    assert str(parameters['move_j_planner']) == 'ruckig_velocity'
    assert str(parameters['speed_percent']) == '20'
    assert str(parameters['enable_timeout']) == '15.0'
    for overrides in (
        {'start_hardware': 'true'},
        {'enable_teleop': 'true'},
        {'auto_enable_on_mode': 'true'},
        {'start_hardware': 'true', 'enable_teleop': 'true', 'start_observer': 'true'},
    ):
        with pytest.raises(ValueError):
            select(**overrides)


def test_move_p_rejects_joint_trajectory_before_sdk_construction(monkeypatch):
    parameters = {}
    def declare(self, name, value):
        if name == 'control_enabled':
            value = True
        elif name == 'trajectory_action':
            value = '/joint_trajectory'
        elif name == 'control_backend':
            value = 'move_p'
        parameters[name] = value
        return NS(value=value)
    monkeypatch.setattr(piper_end_pose_node.Node, '__init__', lambda *args: None)
    monkeypatch.setattr(piper_end_pose_node.Node, 'declare_parameter', declare)
    monkeypatch.setattr(piper_end_pose_node.Node, 'get_parameter',
                        lambda self, name: NS(value=parameters[name]))
    sdk = Mock()
    monkeypatch.setattr(piper_end_pose_node, 'AgxAdapter', sdk)
    with pytest.raises(ValueError, match='trajectory_action'):
        piper_end_pose_node.PiperEndPoseNode()
    # The action check needs the backend declaration, which follows the action name.
    sdk.assert_not_called()


def make_planner_node_init(monkeypatch, overrides):
    parameters = {}

    def declare(self, name, value):
        value = overrides.get(name, value)
        parameters[name] = value
        return NS(value=value)

    monkeypatch.setattr(piper_end_pose_node.Node, '__init__', lambda *args: None)
    monkeypatch.setattr(piper_end_pose_node.Node, 'declare_parameter', declare)
    monkeypatch.setattr(piper_end_pose_node.Node, 'get_parameter',
                        lambda self, name: NS(value=parameters[name]))
    sdk = Mock()
    monkeypatch.setattr(piper_end_pose_node, 'AgxAdapter', sdk)
    return sdk


def test_ruckig_planner_requires_move_j_without_trajectory_before_sdk(monkeypatch):
    for planner in ('ruckig_velocity', 'ruckig_position'):
        for overrides in (
            {'control_enabled': True, 'control_backend': 'move_p',
             'move_j_planner': planner},
            {'control_enabled': True, 'trajectory_action': '/joint_trajectory',
             'move_j_planner': planner},
        ):
            sdk = make_planner_node_init(monkeypatch, overrides)
            with pytest.raises(ValueError, match='move_j_planner'):
                piper_end_pose_node.PiperEndPoseNode()
            sdk.assert_not_called()

    sdk = make_planner_node_init(monkeypatch, {
        'control_enabled': True,
        'move_j_planner': 'ruckig_position',
        'ruckig_synchronization': 'bogus',
    })
    with pytest.raises(ValueError, match='ruckig_synchronization'):
        piper_end_pose_node.PiperEndPoseNode()
    sdk.assert_not_called()

    # MIT backend allows Ruckig planners, rejects trajectory_action, validates gains/model.
    sdk = make_planner_node_init(monkeypatch, {
        'control_enabled': True,
        'control_backend': 'mit',
        'trajectory_action': '/joint_trajectory',
    })
    with pytest.raises(ValueError, match='trajectory_action'):
        piper_end_pose_node.PiperEndPoseNode()
    sdk.assert_not_called()

    for bad_overrides, pattern in (
        ({'mit_kp': [-1.0] * 6}, 'mit_kp'),
        ({'mit_kd': [6.0] * 6}, 'mit_kd'),
        ({'mit_gravity_scale': 1.5}, 'mit_gravity_scale'),
        ({'mit_torque_signs': [1.0, 2.0, 1.0, 1.0, 1.0, 1.0]}, 'mit_torque_signs'),
    ):
        sdk = make_planner_node_init(monkeypatch, {
            'control_enabled': True,
            'control_backend': 'mit',
            **bad_overrides,
        })
        with pytest.raises(ValueError, match=pattern):
            piper_end_pose_node.PiperEndPoseNode()
        sdk.assert_not_called()

    sdk = make_planner_node_init(monkeypatch, {
        'control_enabled': True,
        'control_backend': 'mit',
        'move_j_planner': 'ruckig_position',
        'speed_percent': 101,
    })
    with pytest.raises(ValueError, match='speed_percent'):
        piper_end_pose_node.PiperEndPoseNode()
    sdk.assert_not_called()


def test_direct_control_is_disallowed_before_sdk_construction(monkeypatch):
    sdk = Mock()
    monkeypatch.setattr(piper_end_pose_node.Node, '__init__', lambda *args: None)
    monkeypatch.setattr(piper_end_pose_node.Node, 'declare_parameter',
                        lambda self, name, value: NS(value=value))
    monkeypatch.setattr(piper_end_pose_node, 'AgxAdapter', sdk)
    with pytest.raises(ValueError, match='control_enabled=true'):
        piper_end_pose_node.PiperEndPoseNode()
    sdk.assert_not_called()


def test_default_installation_pos_is_zero(monkeypatch):
    import yaml

    config_path = Path(__file__).resolve().parents[1] / 'config' / 'teleop.yaml'
    config = yaml.safe_load(config_path.read_text())
    assert config['piper_end_pose_node']['ros__parameters']['installation_pos'] == 0

    declared = {}

    def declare(self, name, value):
        if name == 'control_enabled':
            value = True
        elif name == 'speed_percent':
            value = 101  # stop before hardware/SDK construction
        declared[name] = value
        return NS(value=value)

    sdk = Mock()
    monkeypatch.setattr(piper_end_pose_node.Node, '__init__', lambda *args: None)
    monkeypatch.setattr(piper_end_pose_node.Node, 'declare_parameter', declare)
    monkeypatch.setattr(piper_end_pose_node.Node, 'get_parameter',
                        lambda self, name: NS(value=declared[name]))
    monkeypatch.setattr(piper_end_pose_node, 'AgxAdapter', sdk)
    with pytest.raises(ValueError, match='speed_percent'):
        piper_end_pose_node.PiperEndPoseNode()
    assert declared['installation_pos'] == 0
    assert declared['move_j_ready_joints_deg'] == [0.0, 3.0, -5.0, 0.0, 2.0, 0.0]
    sdk.assert_not_called()


def test_ready_pose_config_and_validation_before_sdk(monkeypatch):
    import yaml

    config_path = Path(__file__).resolve().parents[1] / 'config' / 'teleop.yaml'
    config = yaml.safe_load(config_path.read_text())
    end_params = config['piper_end_pose_node']['ros__parameters']
    joy_params = config['piper_joy_pose_node']['ros__parameters']
    assert end_params['move_j_ready_joints_deg'] == [
        0.0, 3.0, -5.0, 0.0, 2.0, 0.0,
    ]
    assert end_params['command_rate'] == 200.0
    assert end_params['state_rate'] == 100.0
    assert joy_params['rate'] == 200.0
    assert joy_params['tracking_lead'] < end_params['max_tracking_mm']

    for bad_pose in (
        [0.0, 20.0],
        [0.0, 20.0, -30.0, 0.0, 10.0, float('nan')],
        [0.0, True, -30.0, 0.0, 10.0, 0.0],
        [0.0, 0.0, -10.0, 0.0, 0.0, 0.0],   # J2 sits on 0 deg hard limit
        [0.0, 20.0, 0.0, 0.0, 10.0, 0.0],   # J3 sits on 0 deg hard limit
        [0.0, 190.0, -30.0, 0.0, 10.0, 0.0],
        [0.0, 20.0, -30.0, 0.0, 10.0, 125.0],  # outside baseline J6 limit
    ):
        sdk = make_planner_node_init(monkeypatch, {
            'control_enabled': True,
            'move_j_ready_joints_deg': bad_pose,
        })
        with pytest.raises(ValueError, match='move_j_ready_joints_deg'):
            piper_end_pose_node.PiperEndPoseNode()
        sdk.assert_not_called()

    # All-zero remains valid to disable the post-homing ready-pose stage.
    sdk = make_planner_node_init(monkeypatch, {
        'control_enabled': True,
        'speed_percent': 101,
        'move_j_ready_joints_deg': [0.0] * 6,
    })
    with pytest.raises(ValueError, match='speed_percent'):
        piper_end_pose_node.PiperEndPoseNode()
    sdk.assert_not_called()


def test_passive_listener_records_can_frame_without_sending(monkeypatch):
    stop = Mock()
    stop.is_set.side_effect = [False, True]
    bus = Mock()
    bus.recv.return_value = struct.pack('=IB3x8s', 0x2A2, 8, bytes(8))
    monkeypatch.setattr(feedback_health.socket, 'socket', Mock(return_value=bus))
    n = len(feedback_health.FRAME_IDS)
    seen = Array('d', n)
    counts = [0] * n
    feedback_health._listen('unused', seen, [0.] * n, counts, [0.] * n, NS(value=0), stop)
    assert counts[feedback_health.FRAME_IDS.index(0x2A2)] == 1
    assert [call[0] for call in bus.mock_calls] == [
        'setsockopt', 'setsockopt', 'bind', 'settimeout', 'recv', 'close',
    ]


def test_feedback_health_queries_staleness_and_recent_groups():
    now = time.monotonic()
    seen = Array('d', len(feedback_health.FRAME_IDS))
    seen[feedback_health.FRAME_INDEX[0x2A2]] = now
    seen[feedback_health.FRAME_INDEX[0x2A3]] = now - 10.0
    health = NS(seen=seen, failure=NS(value=0),
                process=NS(is_alive=lambda: True))
    health.is_healthy = lambda: feedback_health.FeedbackHealth.is_healthy(health)
    stale_ids = feedback_health.FeedbackHealth.stale_ids
    groups_seen = feedback_health.FeedbackHealth.groups_seen_within
    assert stale_ids(health, [0x2A2, 0x2A3], timeout=5) == [0x2A3]
    assert stale_ids(health, [0x2A2], timeout=5) == []
    assert groups_seen(health, ((0x2A2,), (0x2A3,)), timeout=5) is False
    seen[feedback_health.FRAME_INDEX[0x2A3]] = now
    assert groups_seen(health, ((0x2A2,), (0x2A3,)), timeout=5) is True
    health.failure.value = 1
    assert stale_ids(health, [0x2A2]) == [0x2A2]
