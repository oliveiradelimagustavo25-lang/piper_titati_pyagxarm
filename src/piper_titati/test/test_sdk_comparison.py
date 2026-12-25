"""V189 SDK and A's wire expectations, with only an in-memory python-can bus."""
from collections import deque
import errno
import json
import math
import socket
import struct
from types import SimpleNamespace as NS
from unittest.mock import Mock

import can
import pytest
from pyAgxArm import ArmModel, PiperFW, resolve_firmware_profile

from piper_titati import agx_adapter, piper_end_pose_node as node


class MemoryBus:
    def __init__(self):
        self.state = can.BusState.ACTIVE
        self.frames = []
        self.failure = None
        self.clock = 0.
        self.records = deque(maxlen=1024)

    def send(self, frame):
        if self.failure == frame.arbitration_id:
            raise OSError(errno.ENOBUFS, 'No buffer space available')
        self.frames.append((frame.arbitration_id, bytes(frame.data)))

    def shutdown(self):
        pass

    def feed(self, can_id, data, age=0., **flags):
        self.receive(can.Message(arbitration_id=can_id, data=data,
                                 timestamp=1000. + self.clock - age,
                                 is_extended_id=False, **flags))

    def status(self, mode=1, ctrl=1, error=0, teach=0, arm=0):
        self.feed(0x2A1, struct.pack('>6BH', ctrl, arm, mode, teach, 0, 0, error))

    def sample(self, joints=(0,)*6, pose=(0,)*6, mode=1, enabled=6):
        self.status(mode)
        for i in range(6):
            self.feed(0x261 + i, bytes(5) + bytes([0x40 if i < enabled else 0, 0, 0]))
        for base, values in ((0x2A2, pose), (0x2A5, joints)):
            for i in range(3):
                self.feed(base + i, struct.pack('>ii', *values[i*2:i*2+2]))

    def ids(self):
        return [i for i, data in self.frames]


@pytest.fixture
def bus(monkeypatch):
    transport = MemoryBus()
    clock = NS(time=lambda: 1000. + transport.clock, monotonic=lambda: transport.clock,
               monotonic_ns=lambda: round(transport.clock * 1e9))
    monkeypatch.setattr(agx_adapter, 'time', clock)
    monkeypatch.setattr(node, 'time', clock)
    monkeypatch.setattr(socket, 'socket', Mock(side_effect=AssertionError('No socket allowed')))
    factory = Mock(return_value=transport)
    monkeypatch.setattr(can.interface, 'Bus', factory)
    sdk = agx_adapter.AgxAdapter('memory-only', transport.records)
    factory.assert_not_called()
    ctx = sdk.arm.get_context()
    monkeypatch.setattr(ctx, 'start_th', lambda: None)
    transport.receive = ctx.get_comm().get_callback()
    transport.sdk = sdk
    sdk.ConnectPort()
    factory.assert_called_once()
    transport.startup = transport.frames
    transport.frames = []
    try:
        yield transport
    finally:
        sdk.DisconnectPort()


def test_v189_startup_queries_and_defaults(bus):
    assert resolve_firmware_profile(ArmModel.PIPER, 'S-V1.9-1') == PiperFW.V189
    assert '.piper.versions.v189.' in type(bus.sdk.arm).__module__
    assert not bus.sdk.arm.get_auto_set_motion_mode_enabled()
    assert bus.sdk.arm.get_joint_limits_enabled()
    assert bus.sdk.arm.get_config()['joint_limits']['joint6'] == [-2.09439, 2.09439]
    assert bus.startup == [(0x472, bytes([j, kind]) + bytes(6))
                           for kind in (1, 2) for j in range(1, 7)] + [
                               (0x4AF, bytes([1]) + bytes(7))]
    with pytest.raises(ValueError):
        bus.sdk.JointCtrl(0, 0, 0, 0, 0, 121000)
    with pytest.raises(ValueError):
        bus.sdk.EndPoseCtrl(0, 0, 0, 0, 91000, 0)
    assert not bus.frames


@pytest.mark.parametrize('speed,installation', [(20, 0), (30, 1), (80, 2), (20, 3)])
@pytest.mark.parametrize(('mode', 'method', 'target', 'target_ids'), [
    (0x01, 'JointCtrl', (0, 30_000, -20_000, 4_000, 30_000, -8_000),
     [0x155, 0x156, 0x157]),
    (0x00, 'EndPoseCtrl', (100_000, -10_000, 200_000, 0, 85_000, -3_000),
     [0x152, 0x153, 0x154]),
])
def test_official_sdk_sends_the_expected_target_space(
        bus, speed, installation, mode, method, target, target_ids):
    bus.sdk.MotionCtrl_2(1, mode, speed, 0, 0, installation)
    getattr(bus.sdk, method)(*target)
    assert bus.ids() == [0x151, *target_ids]
    assert bus.frames[0][1] == bytes([1, mode, speed, 0, 0, installation, 0, 0])
    assert struct.unpack('>6i', b''.join(data for _, data in bus.frames[1:])) == target


@pytest.fixture
def receiver(bus):
    # Execute callbacks without Node.__init__, a ROS graph, or a hardware lock.
    n = object.__new__(node.PiperEndPoseNode)
    n.__dict__.update(
        piper=bus.sdk, can_tx_trace=bus.records, had_standard_feedback=True,
        feedback_fault_kinds=set(), ready_pub=Mock(), get_logger=lambda: logger,
        get_parameter=lambda name: NS(value=getattr(n, name)), feedback_health=NS(
            stale_ids=lambda *args: [], groups_seen_within=lambda *args: False,
            diagnostics=lambda ids: {}),
        mode_active=True, mode_armed=True, mode_sticks_neutral=True, mode_joy_time=0.,
        teleop_state=node.TeleopState.WAITING, teleop_blocked=True, target=None,
        control_backend='move_j', trajectory=None, trajectory_pending=None,
        joint_planner=None, auto_enable_on_mode=True, speed=20, installation_pos=1,
        enable_started=0., last_enable_attempt=-1., enable_timeout=15.,
        feedback_wait_started=None, limits_verified=True, limit_readback=None,
        move_j_homing_timeout=15., move_j_homing_settle_time=.5,
        move_j_homing_tolerance_deg=.2, joint_limit_tolerance_deg=.5,
        last_joint_command=None, last_joint_send_time=None, last_joint_velocity=None,
        max_joint_accel_deg_s2=160., max_joint_lead_deg=2., max_joint_step_deg=.5,
        fk_mismatch_mm=6., fk_mismatch_deg=6., max_step_mm=2.5, max_rotation_deg=1.,
        max_tracking_mm=5., max_tracking_deg=5., command_timeout=.3,
        last_send_time=None, last_move_j_refresh=float('-inf'), send_window_count=0,
        send_window_start=0., max_send_gap=0., joint_trace=deque(maxlen=16),
        fk=node.C_PiperForwardKinematics(1),
        teleop_limits=[tuple(map(math.degrees, pair))
                       for pair in agx_adapter.BASELINE_LIMITS_RAD])
    logger = Mock()
    return n


def test_feedback_units_error_and_oldest_timestamp(receiver, bus):
    pose = (123456, -80009, 102030, -179999, 89999, -32221)
    joints = (-1567, 28111, -79777, 777, 10588, 12345)
    bus.sample(joints=joints, pose=pose, enabled=5)
    bus.feed(0x2A5, struct.pack('>ii', *joints[:2]), age=.25)
    assert bus.sdk.GetArmJointMsgs().time_stamp == 999.75
    assert receiver.get_pose_raw() == list(pose)
    assert receiver.get_joint_angles() == [x/1000 for x in joints]
    assert bus.sdk.GetArmEnableStatus() == [True]*5 + [False]
    bus.status(error=0x420a)
    assert bus.sdk.GetArmStatus().arm_status.err_code == 0x420a
    status_text = str(bus.sdk.GetArmStatus())
    assert 'Joint 2 Angle Limit Status: True' in status_text
    assert 'Joint 4 Communication Status: True' in status_text
    with pytest.raises(RuntimeError, match='Arm error code'):
        receiver.check_enable_feedback()


def test_partial_or_malformed_group_cannot_supply_zero_feedback(bus):
    bus.feed(0x2A5, bytes(8))
    bus.feed(0x2A6, bytes(7))
    bus.feed(0x2A7, bytes(8))
    with pytest.raises(node.FeedbackUnavailable, match='0x2a6'):
        bus.sdk.GetArmJointMsgs()


def test_raw_entry_enable_mode_and_settled_homing(receiver, bus, monkeypatch):
    n = receiver
    bus.sample(mode=0, enabled=0)
    # Independent limit responses, separate from the SDK callback.
    raw = object.__new__(node.LimitReadback)
    raw.pending, raw.responses = set(node.LIMIT_RESPONSE_IDS), {}
    frames = deque(struct.pack('=IB3x8s', can_id, 8, struct.pack('>BhhHB', j, 100, -100, 300, 0))
                   for can_id, j in sorted(raw.pending) if (can_id, j) != (0x47c, 6))

    def receive(size):
        if not frames:
            raise BlockingIOError
        return frames.popleft()

    raw.bus = NS(recv=receive, close=Mock())
    n.limits_verified = False
    n.can_name = 'memory-only'
    monkeypatch.setattr(node, 'LimitReadback', lambda channel: raw)
    n.enable_tick()
    assert bus.frames == bus.startup[:12] and not n.limits_verified
    bus.frames.clear()
    frames.append(struct.pack('=IB3x8s', 0x47c, 8, struct.pack('>BH5x', 6, 500)))
    n.enable_tick()
    assert n.limits_verified
    assert bus.frames == [(0x471, bytes([7, 2])+bytes(6))]
    bus.sample(mode=0, enabled=5)
    n.enable_tick()
    assert n.teleop_state is node.TeleopState.WAITING
    bus.sample(mode=0)
    n.enable_tick()
    assert n.teleop_state is node.TeleopState.HOMING
    n.send_command()
    bus.clock = .02
    n.send_command()
    assert bus.ids() == [0x471, 0x151, 0x151]
    n.teleop_callback(NS(data=[10.]*6))
    assert n.target is None
    for tick in range(2, 28):
        bus.clock = tick * .02
        n.mode_joy_time = bus.clock
        bus.sample(joints=(0, 201 if tick == 2 else 0, 0, 0, 0, 0))
        n.send_command()
        assert n.teleop_state is node.TeleopState.HOMING
    bus.clock = .56
    bus.sample()
    n.send_command()
    assert n.teleop_state is node.TeleopState.READY and n.teleop_blocked
    assert n.last_joint_command == [0]*6
    assert bus.ids().count(0x155) == 27
    assert all(data == bytes(8) for i, data in bus.frames if 0x155 <= i <= 0x157)
    assert 6 <= bus.ids().count(0x151) <= 7
    assert all(bus.ids()[i+1] == 0x155 for i in range(3, len(bus.frames))
               if bus.ids()[i] == 0x151)


def test_raw_entry_homing_then_ready_pose_wire_frames(receiver, bus):
    n = receiver
    ready_deg = [0.0, 3.0, -5.0, 0.0, 2.0, 0.0]
    ready_mdeg = (0, 3_000, -5_000, 0, 2_000, 0)
    n.move_j_ready_joints_deg = ready_deg
    bus.sample()
    n.enable_tick()
    assert n.teleop_state is node.TeleopState.HOMING
    assert n.homing_phase == 'zero'
    # Settle at zero (0.5 s: tick 0 sets settled_since=0.0, tick 25 reaches 0.50 s).
    for tick in range(25):
        bus.clock = tick * .02
        n.mode_joy_time = bus.clock
        bus.sample(joints=(0,) * 6)
        n.send_command()
        assert n.teleop_state is node.TeleopState.HOMING
        assert n.homing_phase == 'zero'
    bus.clock = .50
    n.mode_joy_time = bus.clock
    bus.sample(joints=(0,) * 6)
    n.send_command()
    assert n.teleop_state is node.TeleopState.HOMING
    assert n.homing_phase == 'ready'
    start = len(bus.frames)
    # Move and settle at ready pose (tick 26 sets settled_since=0.52, tick 51 reaches 1.02 s).
    for tick in range(26, 51):
        bus.clock = tick * .02
        n.mode_joy_time = bus.clock
        bus.sample(joints=ready_mdeg)
        n.send_command()
        assert n.teleop_state is node.TeleopState.HOMING
        assert n.homing_phase == 'ready'
    bus.clock = 1.02
    n.mode_joy_time = bus.clock
    bus.sample(joints=ready_mdeg)
    n.send_command()
    assert n.teleop_state is node.TeleopState.READY
    assert n.homing_phase is None
    assert n.last_joint_command == list(ready_mdeg)
    ready_frames = [data for can_id, data in bus.frames[start:] if 0x155 <= can_id <= 0x157]
    assert len(ready_frames) >= 3
    assert struct.unpack('>6i', b''.join(ready_frames[:3])) == ready_mdeg


def test_one_second_ready_direct_order_and_frequency(receiver, bus):
    n = receiver
    n.teleop_state, n.teleop_blocked = node.TeleopState.READY, False
    joints = (0, 26969, -1087, 1712, 23313, 3075)
    pose = tuple(round(v * 1000) for v in node.fk_pose(n.fk, [j/1000 for j in joints]))
    n.target = list(pose)
    n.target[0] += 100
    mode_ticks = []
    for tick in range(50):
        bus.clock = tick * .02
        n.mode_joy_time = n.last_target_time = bus.clock
        bus.sample(joints=joints, pose=pose)
        start = len(bus.frames)
        n.send_command()
        assert n.teleop_state is node.TeleopState.READY
        assert bus.ids()[start:] in ([0x155, 0x156, 0x157], [0x155, 0x156, 0x157, 0x151])
        if bus.frames[-1][0] == 0x151:
            mode_ticks.append(tick)
    assert bus.ids().count(0x155) == 50
    # A's >= .1 test at tick * .02 can land one period later due to float rounding.
    assert mode_ticks == [0, 5, 10, 16, 22, 27, 33, 39, 45]


def test_alternate_family_saves_tx_evidence_and_locks(receiver, bus, monkeypatch, tmp_path):
    monkeypatch.setenv('XDG_STATE_HOME', str(tmp_path))
    bus.sample()
    receiver.enable_tick()
    receiver.send_command()
    receiver.feedback_health.groups_seen_within = lambda *args: True
    receiver.publish_state()
    assert receiver.teleop_state is node.TeleopState.FAULT
    path, = (tmp_path / 'piper_titati').glob('can-fault-*.json')
    record = json.loads(path.read_text())
    assert record['kind'] == 'alternate'
    assert record['sdk_sends'][-1][1:3] == ['0x157', '0000000000000000']


def test_suppressed_or_implicit_mode_is_a_fault(bus, monkeypatch):
    ctx = bus.sdk.arm.get_context()
    with monkeypatch.context() as patch:
        patch.setattr(ctx, 'should_send_tx_frame', lambda frame: False)
        with pytest.raises(RuntimeError, match='Missing.*0x151'):
            bus.sdk.MotionCtrl_2(1, 1, 20, 0, 0, 1)
    bus.sdk.arm.set_auto_set_motion_mode_enabled(True)
    with pytest.raises(RuntimeError, match='Unexpected.*0x151'):
        bus.sdk.JointCtrl(*([0] * 6))
    assert not bus.frames


def test_inactive_bus_rejects_enable_and_locks(bus, receiver):
    bus.sample(enabled=0)
    bus.state = can.BusState.PASSIVE
    receiver.enable_tick()
    assert receiver.teleop_state is node.TeleopState.FAULT
    assert not bus.frames
    assert bus.records[-1][1:] == ('0x471', '0702000000000000', 'RuntimeError')


@pytest.mark.parametrize('fault', [
    'enable_loss', 'arm', 'error', 'teach', 'stale_joint', 'future_pose', 'stale_driver',
    'alternate', 'send', 2, 3, 4, 5, 7,
])
def test_homing_fault_latches_and_stops(receiver, bus, fault):
    n = receiver
    bus.sample()
    n.enable_tick()
    assert n.teleop_state is node.TeleopState.HOMING
    if isinstance(fault, int):
        bus.feed(0x265, bytes(5) + bytes([0x40 | (1 << fault), 0, 0]))
    elif fault == 'enable_loss':
        bus.sample(enabled=5)
    elif fault == 'arm':
        bus.status(arm=7)
    elif fault == 'error':
        bus.status(error=1)
    elif fault == 'teach':
        bus.status(teach=1)
    elif fault == 'stale_joint':
        bus.feed(0x2A5, bytes(8), age=.51)
    elif fault == 'future_pose':
        bus.feed(0x2A2, bytes(8), age=-1.)
    elif fault == 'stale_driver':
        bus.feed(0x265, bytes(8), age=1.1)
    elif fault == 'alternate':
        n.feedback_health.groups_seen_within = lambda *args: True
    else:
        bus.failure = 0x156
    n.send_command()
    assert n.teleop_state is node.TeleopState.FAULT and not n.mode_armed
    if fault == 'send':
        assert bus.ids() == [0x151, 0x155]
        assert bus.records[-1][1:] == ('0x156', '0000000000000000', 'OSError')
    else:
        assert not bus.frames
    bus.frames.clear()
    bus.sample()
    n.enable_tick()
    assert n.teleop_state is node.TeleopState.FAULT and not bus.frames
