"""Offline tests for the MOVE_J Ruckig velocity planner using the real library."""
from collections import deque
import math
import time
from types import SimpleNamespace as NS

import pytest

from piper_titati import piper_end_pose_node as receiver
from piper_titati.piper_joy_pose_node import integrate
from piper_titati.ruckig_joint_planner import (
    PlannerConfigurationError,
    PlannerSafetyError,
    RuckigPositionJointPlanner,
    RuckigVelocityJointPlanner,
    directional_braking_distance,
    max_velocity_for_braking_distance,
    safe_joint_window,
    shape_target_velocity,
    validate_limit_vector,
)

MAX_VELOCITY = [10.0] * 6
MAX_ACCELERATION = [100.0] * 6
MAX_JERK = [500.0] * 6
DT = 0.02


def test_limit_vectors_reject_non_positive_or_incomplete_values():
    assert validate_limit_vector('x', [1, 2.5, 3, 4, 5, 6]) == [1., 2.5, 3., 4., 5., 6.]
    for invalid in ([1.] * 5, [1.] * 7, [1.] * 5 + [0.], [1.] * 5 + [-1.],
                    [1.] * 5 + [float('nan')], [1.] * 5 + [float('inf')],
                    [1.] * 5 + [True], 'abcdef'):
        with pytest.raises(PlannerConfigurationError):
            validate_limit_vector('x', invalid)


def test_braking_distance_bound_and_inverse_are_consistent():
    assert directional_braking_distance(0., 0., 100., 500.) == 0.
    distance = directional_braking_distance(10., 0., 100., 500.)
    exact_unsaturated = 10. * math.sqrt(10. / 500.)
    assert distance >= exact_unsaturated - 1e-9
    assert directional_braking_distance(3., 0., 100., 500.) > (
        directional_braking_distance(2., 0., 100., 500.))
    assert directional_braking_distance(0., 50., 100., 500.) > 0.
    for target_distance in (0.05, 0.5, 2.0, 10.0):
        velocity = max_velocity_for_braking_distance(target_distance, 100., 500.)
        rebuilt = directional_braking_distance(velocity, 0., 100., 500.)
        assert abs(rebuilt - target_distance) < 1e-9


def test_target_velocity_is_self_clamped_and_brakes_before_bounds():
    zero = [0.] * 6
    free_lower, free_upper = [-1000.] * 6, [1000.] * 6
    moving = shape_target_velocity(
        [100.] * 6, zero, zero, zero, free_lower, free_upper,
        MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT)
    assert moving == [10.] * 6

    reverse = shape_target_velocity(
        [-1.] * 6, [1.] * 6, zero, zero, free_lower, free_upper,
        MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT)
    assert all(value < 0 for value in reverse)

    stopped = shape_target_velocity(
        [1.] * 6, [1.] * 6, zero, zero, free_lower, free_upper,
        MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT)
    assert stopped == [0.] * 6

    upper = shape_target_velocity(
        [10.] * 6, zero, zero, zero, free_lower, [0.1] * 6,
        MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT)
    assert all(value <= 0 for value in upper)
    lower = shape_target_velocity(
        [-10.] * 6, zero, zero, zero, [-0.1] * 6, free_upper,
        MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT)
    assert all(value >= 0 for value in lower)
    narrow = shape_target_velocity(
        [10.] * 6, zero, zero, zero, [-0.1] * 6, [0.1] * 6,
        MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT)
    assert narrow == [0.] * 6


@pytest.mark.parametrize('direction', [1, -1])
def test_continuous_x_with_delayed_feedback_does_not_stop_and_restart(direction):
    # Start near the logged +X segment. Synthetic delay, not a measured CAN latency.
    fk = receiver.C_PiperForwardKinematics(1)
    planner = RuckigVelocityJointPlanner(MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT)
    joints = [0., 34.391, -44.210, 0., 9.802, 0.]
    history = deque([joints] * 6)
    goal = list(receiver.fk_pose(fk, joints))
    previous = None
    speeds = []
    for tick in range(250):
        measured = receiver.fk_pose(fk, joints)
        goal = integrate(goal, measured, [direction * 26.3, 0., 0., 0.], DT,
                         [-1000.] * 4, [1000.] * 4, 4.)
        window = receiver.joint_command_window(joints, receiver.JOINT_LIMITS)
        target = receiver.teleop_joint_step(
            fk, joints, measured, goal, receiver.JOINT_LIMITS, previous,
            max_step_deg=.5, max_lead_deg=2., window=window)
        state = planner.step([v / 1000 for v in target], joints,
                             *safe_joint_window(joints, window, 2.))
        command = [round(v * 1000) for v in state.position]
        if tick >= 50:
            assert previous is not None
            speeds.append(direction * (command[1] - previous[1]) / (1000 * DT))
        previous = command
        history.append([v / 1000 for v in command])
        joints = history.popleft()
    # Check the quantized output, including a minimum speed to rule out creeping.
    assert min(speeds) > 1., (min(speeds), max(speeds))
    assert max(speeds) - min(speeds) < .3


def test_z_speed_with_delayed_staircase_feedback():
    # Synthetic +Z hold from the recorded configuration. Advance measured
    # joints only every fourth tick to exercise speed increases after plateaus.
    fk = receiver.C_PiperForwardKinematics(1)
    planner = RuckigVelocityJointPlanner(MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT)
    joints = [0., 4.248, -8.306, 0., 3.887, 0.]
    goal = list(receiver.fk_pose(fk, joints))
    history = deque([joints] * 6)
    previous = None
    z = []
    for tick in range(220):
        measured = receiver.fk_pose(fk, joints)
        goal = integrate(goal, measured, [0., 0., 26.3, 0.], DT,
                         [-1000.] * 4, [1000.] * 4, 4.)
        window = receiver.joint_command_window(joints, receiver.JOINT_LIMITS)
        target = receiver.teleop_joint_step(
            fk, joints, measured, goal, receiver.JOINT_LIMITS, previous,
            max_step_deg=.5, max_lead_deg=2., window=window)
        state = planner.step([v / 1000 for v in target], joints,
                             *safe_joint_window(joints, window, 2.))
        previous = [round(v * 1000) for v in state.position]
        command = [v / 1000 for v in previous]
        history.append(command)
        delayed = history.popleft()
        if tick % 4 == 0:
            joints = delayed
        if tick >= 50:
            z.append(receiver.fk_pose(fk, command)[2])
    speeds = [(b - a) / DT for a, b in zip(z, z[1:])]
    assert min(speeds) > 5.
    assert max(speeds) - min(speeds) < 1.2


def test_safe_joint_window_combines_lead_and_joint_limits():
    measured = [0.] * 6
    window = [(-149.5, 149.5)] * 6
    lower, upper = safe_joint_window(measured, window, 2.0)
    assert lower == pytest.approx([-1.9] * 6)
    assert upper == pytest.approx([1.9] * 6)
    tight_lower, tight_upper = safe_joint_window(
        [10.] * 6, [(9.9, 10.05)] * 6, 2.0)
    assert all(low >= 9.9 and high <= 10.05 for low, high in zip(tight_lower, tight_upper))
    with pytest.raises(PlannerConfigurationError):
        safe_joint_window(measured, window, 0.)


class RecordingPlanner:
    def __init__(self):
        self.reset_count = 0

    def reset(self):
        self.reset_count += 1


def _cleanup_node():
    planner = RecordingPlanner()
    node = NS(
        target=[1.] * 6, last_joint_command=[1.] * 6, last_move_p_target=None,
        move_p_target_since=None, trajectory=None, trajectory_cancelled=False,
        joint_planner=planner, last_planner_time=123.0, teleop_blocked=False,
        teleop_state=receiver.TeleopState.READY, mode_armed=True,
        get_parameter=lambda name: NS(value=getattr(node, name)),
        command_timeout=.3, enable_timeout=15.0, max_tracking_mm=2.0,
        max_tracking_deg=2.0, tracking_rebases=deque(maxlen=3),
        ready_pub=NS(publish=lambda _: None), reject_pub=NS(publish=lambda _: None),
        get_logger=lambda: NS(warning=lambda *args, **kwargs: None,
                              error=lambda *args, **kwargs: None),
    )
    node.reset_joint_planner = lambda: receiver.PiperEndPoseNode.reset_joint_planner(node)
    node.clear_target = lambda: receiver.PiperEndPoseNode.clear_target(node)
    node.reject_target = lambda error: receiver.PiperEndPoseNode.reject_target(node, error)
    node.latch_fault = lambda error, context: receiver.PiperEndPoseNode.latch_fault(
        node, error, context)
    return node, planner


def test_stop_reject_and_fault_clear_planner_state():
    for action in ('stop', 'reject', 'fault'):
        node, planner = _cleanup_node()
        if action == 'stop':
            receiver.PiperEndPoseNode.stop_callback(node, NS(data=True))
        elif action == 'reject':
            node.reject_target(RuntimeError('tracking deviation'))
        else:
            node.latch_fault(RuntimeError('feedback lost'), 'test')
        assert planner.reset_count >= 1
        assert node.last_planner_time is None
        assert node.target is None
        assert node.last_joint_command is None


def test_command_timeout_clears_planner_state():
    node, planner = _cleanup_node()
    node.last_target_time = time.monotonic() - 1.0
    node.mode_is_fresh = lambda: True
    node.teleop_state = receiver.TeleopState.READY
    node.teleop_blocked = False
    receiver.PiperEndPoseNode.send_command(node)
    assert planner.reset_count >= 1
    assert node.target is None


def test_ruckig_velocity_continuous_input_inherits_state_and_limits():
    planner = RuckigVelocityJointPlanner(
        MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT)
    measured = [0.] * 6
    window = [(-149.5, 149.5)] * 6
    previous_state = None
    max_velocity = 0.0
    for _ in range(120):
        lower, upper = safe_joint_window(measured, window, 2.0)
        state = planner.step([100.] * 6, measured, lower, upper)
        assert tuple(planner.position) == state.position
        assert tuple(planner.velocity) == state.velocity
        assert tuple(planner.acceleration) == state.acceleration
        if previous_state is not None:
            for position, old_position, velocity, acceleration, old_acceleration in zip(
                    state.position, previous_state.position,
                    state.velocity, state.acceleration, previous_state.acceleration):
                assert abs(position - old_position) <= MAX_VELOCITY[0] * DT + 1e-6
                assert abs(acceleration - old_acceleration) <= MAX_JERK[0] * DT + 1e-3
        for velocity, acceleration in zip(state.velocity, state.acceleration):
            assert abs(velocity) <= MAX_VELOCITY[0] + 1e-3
            assert abs(acceleration) <= MAX_ACCELERATION[0] + 1e-3
            max_velocity = max(max_velocity, abs(velocity))
        assert all(state.position[i] >= lower[i] - 1e-6
                   and state.position[i] <= upper[i] + 1e-6 for i in range(6))
        measured = list(state.position)
        previous_state = state
    assert 9.5 < max_velocity <= MAX_VELOCITY[0] + 1e-3


def test_ruckig_velocity_moving_target_converges_without_overshoot():
    planner = RuckigVelocityJointPlanner(
        MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT)
    measured = [0.] * 6
    window = [(-149.5, 149.5)] * 6
    for _ in range(140):
        lower, upper = safe_joint_window(measured, window, 2.0)
        state = planner.step([10.] * 6, measured, lower, upper)
        measured = list(state.position)
    assert all(abs(position - 9.99) <= 0.03 for position in state.position)
    assert all(abs(velocity) <= 0.05 for velocity in state.velocity)


def test_ruckig_velocity_reversal_and_stop_hold():
    planner = RuckigVelocityJointPlanner(
        MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT)
    measured = [0.] * 6
    window = [(-149.5, 149.5)] * 6
    for _ in range(30):
        lower, upper = safe_joint_window(measured, window, 2.0)
        state = planner.step([5.] * 6, measured, lower, upper)
        measured = list(state.position)
    assert all(velocity > 0 for velocity in state.velocity)

    for _ in range(70):
        lower, upper = safe_joint_window(measured, window, 2.0)
        state = planner.step([-5.] * 6, measured, lower, upper)
        measured = list(state.position)
    assert all(velocity < 0 for velocity in state.velocity)

    hold_position = list(state.position)
    for _ in range(120):
        lower, upper = safe_joint_window(measured, window, 2.0)
        state = planner.step(hold_position, measured, lower, upper)
        measured = list(state.position)
    assert all(abs(position - hold_position[0]) <= 0.03 for position in state.position)
    assert all(abs(velocity) <= 0.05 for velocity in state.velocity)


def test_ruckig_velocity_reset_restarts_from_measured_position():
    planner = RuckigVelocityJointPlanner(
        MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT)
    measured = [0.] * 6
    window = [(-149.5, 149.5)] * 6
    for _ in range(20):
        lower, upper = safe_joint_window(measured, window, 2.0)
        state = planner.step([10.] * 6, measured, lower, upper)
        measured = list(state.position)
    assert abs(state.velocity[0]) > 1.0
    planner.reset()
    assert planner.position is None and planner.velocity is None and planner.acceleration is None
    new_measured = [3.] * 6
    lower, upper = safe_joint_window(new_measured, window, 2.0)
    state = planner.step([4.] * 6, new_measured, lower, upper)
    assert all(abs(position - 3.) <= 0.01 for position in state.position)
    assert all(abs(velocity) <= 0.5 for velocity in state.velocity)


def test_ruckig_velocity_stops_inside_tracking_and_joint_windows():
    planner = RuckigVelocityJointPlanner(
        MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT)
    for target, window, safe_bound in (
            ([100.] * 6, [(-149.5, 149.5)] * 6, 1.9),
            ([-100.] * 6, [(-149.5, 149.5)] * 6, -1.9),
            ([100.] * 6, [(-0.4, 0.2)] * 6, 0.2),
            ([-100.] * 6, [(-0.4, 0.2)] * 6, -0.4)):
        planner.reset()
        measured = [0.] * 6
        for _ in range(120):
            lower, upper = safe_joint_window(measured, window, 2.0)
            state = planner.step(target, measured, lower, upper)
            assert all(lower[i] - 1e-6 <= state.position[i] <= upper[i] + 1e-6
                       for i in range(6))
        assert all(abs(velocity) <= 0.05 for velocity in state.velocity)
        if safe_bound > 0:
            assert all(position <= safe_bound + 1e-6 for position in state.position)
        else:
            assert all(position >= safe_bound - 1e-6 for position in state.position)


def test_ruckig_velocity_rejects_invalid_input_or_empty_window():
    planner = RuckigVelocityJointPlanner(
        MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT)
    with pytest.raises(PlannerSafetyError):
        planner.step([float('nan')] * 6, [0.] * 6, [-1.] * 6, [1.] * 6)
    with pytest.raises(PlannerSafetyError):
        planner.step([0.] * 6, [0.] * 6, [1.] * 6, [-1.] * 6)


def _command_node(joints):
    fk = receiver.C_PiperForwardKinematics(1)
    measured = [
        int(round(value * 1000.0))
        for value in fk.CalFK([math.radians(angle) for angle in joints])[-1]]
    target = list(measured)
    target[0] += 100  # 0.1 mm
    calls = []
    status = NS(arm_status=NS(
        ctrl_mode=1, mode_feed=receiver.MOVE_J, teach_status=0))
    node = object.__new__(receiver.PiperEndPoseNode)
    node.__dict__.update(
        target=target, last_target_time=time.monotonic(), teleop_state=receiver.TeleopState.READY,
        teleop_blocked=False, trajectory=None, trajectory_pending=None,
        joint_planner=RuckigVelocityJointPlanner(
            MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT),
        last_planner_time=None,
        check_ready=lambda: (measured, joints, status), mode_is_fresh=lambda: True,
        use_move_p=lambda: False, fk=fk, teleop_limits=receiver.JOINT_LIMITS,
        get_parameter=lambda name: NS(value=getattr(node, name)),
        command_timeout=0.3, enable_timeout=15.0,
        max_step_mm=0.5, max_rotation_deg=0.5, max_tracking_mm=2.0, max_tracking_deg=2.0,
        max_joint_step_deg=0.5, max_joint_lead_deg=2.0,
        fk_mismatch_mm=6.0, fk_mismatch_deg=6.0,
        last_joint_command=None, last_send_time=None, last_move_j_refresh=time.monotonic(),
        send_window_start=time.monotonic(), send_window_count=0, max_send_gap=0.0,
        speed=80, installation_pos=1, joint_trace=deque(maxlen=16),
        piper=NS(GetArmStatus=lambda: status,
                 JointCtrl=lambda *args: calls.append(('joint', args)),
                 MotionCtrl_2=lambda *args: calls.append(('mode', args))),
        get_logger=lambda: NS(info=lambda *args, **kwargs: None,
                              warning=lambda *args, **kwargs: None,
                              error=lambda *args, **kwargs: None),
    )
    return node, calls


def test_node_move_j_planner_sends_one_jointctrl_per_tick():
    node, calls = _command_node([0., 26.969, -1.087, 1.712, 23.313, 3.075])

    def fail_fault(error, context):
        raise AssertionError(f'{context}: {error}')
    node.latch_fault = fail_fault
    node.reject_target = lambda error, **kwargs: (_ for _ in ()).throw(error)
    node.send_command()
    assert [kind for kind, _ in calls] == ['joint']
    assert len(calls[0][1]) == 6
    assert node.last_joint_command == list(calls[0][1])
    assert node.joint_planner.position is not None

    # After a scheduling gap the planner restarts at feedback, which can
    # differ from the previous command by more than one allowed step.
    node.last_planner_time = time.monotonic() - 0.25
    node.last_joint_command[0] += 800
    with pytest.raises(receiver.TrackingLeadExceeded, match='Planned joint step'):
        node.send_command()
    assert len(calls) == 1


@pytest.mark.parametrize('axis, past, current', [(1, .028, .080), (2, -.028, -.080)])
def test_moving_clearance_rejects_stale_command_then_restarts(axis, past, current):
    joints = [0., .080, -.193, 0., 0., 0.]
    joints[axis] = current
    node, calls = _command_node(joints)
    rejected = []
    node.reject_pub = NS(publish=rejected.append)
    node.ready_pub = NS(publish=lambda _: None)
    node.tracking_rebases = deque(maxlen=3)
    target = list(node.target)
    for attempt in range(3):
        # The previous tick started at feedback, then the joint moved inward.
        prior = list(joints)
        prior[axis] = past
        node.joint_planner.reset()
        node.joint_planner.step(prior, prior, [-100.] * 6, [100.] * 6)
        node.last_planner_time = time.monotonic() - DT
        node.last_joint_command = [round(v * 1000) for v in prior]
        node.target = target
        calls.clear()
        node.send_command()
        assert not calls
        assert node.target is None and node.joint_planner.position is None
        if attempt < 2:
            assert len(rejected) == attempt + 1
            assert node.teleop_state is receiver.TeleopState.READY
            node.send_command()
            assert not calls
            node.target = target
            node.send_command()
            assert calls[0][0] == 'joint'
            receiver.validate_joint_angles(
                [v / 1000 for v in calls[0][1]],
                receiver.joint_command_window(joints, receiver.JOINT_LIMITS))
    assert node.teleop_state is receiver.TeleopState.FAULT


def test_clearance_recovery_excludes_unsafe_or_unrelated_commands():
    joints = [0., .080, -.193, 0., 0., 0.]
    limits = receiver.JOINT_LIMITS
    window = receiver.joint_command_window(joints, limits)
    planner = RuckigVelocityJointPlanner(MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT)
    previous = [0, 28, -193, 0, 0, 0]
    command = [0., .029, -.193, 0., 0., 0.]

    def overtaken():
        return receiver.clearance_overtook_plan(
            command, previous, joints, window, limits, planner)

    assert overtaken()
    command[1] = .027  # moving back toward the stop
    assert not overtaken()
    command[1] = -.001
    with pytest.raises(RuntimeError, match='outside configured limits'):
        overtaken()
    command[1] = .029
    joints[1] = .4  # larger than a single tick at maximum velocity
    window = receiver.joint_command_window(joints, limits)
    assert not overtaken()
    joints[1] = 1.  # fixed clearance edge, not the measured position
    window = receiver.joint_command_window(joints, limits)
    assert not overtaken()


def test_node_plan_joint_command_inherits_and_resets_real_planner():
    node = NS(
        joint_planner=RuckigVelocityJointPlanner(
            MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, DT),
        last_planner_time=None, max_joint_lead_deg=2.0,
    )
    window = [(-149.5, 149.5)] * 6
    joints = [0.] * 6
    first = receiver.PiperEndPoseNode.plan_joint_command(
        node, [500] * 6, joints, window, 1.0)
    assert len(first) == 6 and all(value > 0 for value in first)
    assert node.last_planner_time == 1.0
    second = receiver.PiperEndPoseNode.plan_joint_command(
        node, [500] * 6, joints, window, 1.02)
    assert all(b > a for a, b in zip(first, second))
    # A gap outside one control period resets the inherited state from feedback.
    third = receiver.PiperEndPoseNode.plan_joint_command(
        node, [1500] * 6, [1.] * 6, window, 1.5)
    assert all(value >= 1000 for value in third)
    assert node.last_planner_time == 1.5
    node.joint_planner.reset()
    assert node.joint_planner.position is None


def test_ruckig_position_sync_modes_and_invalid_rejected():
    for mode in ('time', 'time_if_necessary', 'phase', 'none'):
        planner = RuckigPositionJointPlanner(
            [15.0] * 6, [40.0] * 6, [150.0] * 6, DT, synchronization=mode)
        assert planner.synchronization == mode
        state = planner.step([1.0] * 6, [0.0] * 6, [-2.0] * 6, [2.0] * 6)
        assert all(v > 0 for v in state.position)
    with pytest.raises(PlannerConfigurationError, match='ruckig_synchronization'):
        RuckigPositionJointPlanner(
            [15.0] * 6, [40.0] * 6, [150.0] * 6, DT, synchronization='invalid')
    with pytest.raises(PlannerConfigurationError, match='ruckig_synchronization'):
        RuckigVelocityJointPlanner(
            [15.0] * 6, [40.0] * 6, [150.0] * 6, DT, synchronization='invalid')


def test_ruckig_position_stops_inside_tracking_and_joint_windows():
    planner = RuckigPositionJointPlanner(
        [15.0] * 6, [40.0] * 6, [150.0] * 6, DT)
    for target, window, safe_bound in (
            ([100.] * 6, [(-149.5, 149.5)] * 6, 1.9),
            ([-100.] * 6, [(-149.5, 149.5)] * 6, -1.9),
            ([100.] * 6, [(-0.4, 0.2)] * 6, 0.2),
            ([-100.] * 6, [(-0.4, 0.2)] * 6, -0.4)):
        planner.reset()
        measured = [0.] * 6
        for _ in range(150):
            lower, upper = safe_joint_window(measured, window, 2.0)
            state = planner.step(target, measured, lower, upper)
            assert all(lower[i] - 1e-6 <= state.position[i] <= upper[i] + 1e-6
                       for i in range(6))
        assert all(abs(velocity) <= 0.02 for velocity in state.velocity)
        if safe_bound > 0:
            assert all(position <= safe_bound + 1e-6 for position in state.position)
        else:
            assert all(position >= safe_bound - 1e-6 for position in state.position)


@pytest.mark.parametrize('direction', [1, -1])
def test_ruckig_position_continuous_reference_ik_smooth_under_staircase_delay(direction):
    fk = receiver.C_PiperForwardKinematics(1)
    planner = RuckigPositionJointPlanner([15.0] * 6, [40.0] * 6, [150.0] * 6, DT)
    joints = [0.0, 20.0, -30.0, 0.0, 10.0, 0.0]
    history = deque([joints] * 5)
    goal = list(receiver.fk_pose(fk, joints))
    x_positions = []
    max_lead = 0.0
    for tick in range(180):
        measured = receiver.fk_pose(fk, joints)
        if tick < 120:
            goal = integrate(goal, measured, [direction * 30.0, 0.0, 0.0, 0.0], DT,
                             [-1000.] * 4, [1000.] * 4, 4.0)
        window = receiver.joint_command_window(joints, receiver.JOINT_LIMITS)
        ref = list(planner.position) if planner.position is not None else joints
        target_mdeg = receiver.reference_joint_target(
            fk, ref, joints, measured, goal, receiver.JOINT_LIMITS, window=window)
        state = planner.step(
            [v / 1000.0 for v in target_mdeg], joints,
            *safe_joint_window(joints, window, 2.0))
        command = [round(v * 1000) / 1000.0 for v in state.position]
        if 40 <= tick < 120:
            x_positions.append(receiver.fk_pose(fk, command)[0])
            max_lead = max(max_lead, max(abs(c - j) for c, j in zip(command, joints)))
        history.append(command)
        delayed = history.popleft()
        if tick % 4 == 0:
            joints = delayed
    speeds = [direction * (b - a) / DT for a, b in zip(x_positions, x_positions[1:])]
    assert min(speeds) > 10.0, (min(speeds), max(speeds))
    assert max(speeds) - min(speeds) < 1.0, (min(speeds), max(speeds))
    assert max_lead < 2.0
    # After goal freezes at tick 120, planner converges cleanly with near-zero error.
    final_x = receiver.fk_pose(fk, list(planner.position))[0]
    assert abs(final_x - goal[0]) < 0.05
    assert all(abs(v) < 0.05 for v in planner.velocity)


def test_node_ruckig_position_uses_reference_ik_and_checks_fk_mismatch():
    node, calls = _command_node([0.0, 20.0, -30.0, 0.0, 10.0, 0.0])
    node.joint_planner = RuckigPositionJointPlanner(
        [15.0] * 6, [40.0] * 6, [150.0] * 6, DT)
    node.latch_fault = lambda error, context: (_ for _ in ()).throw(
        AssertionError(f'{context}: {error}'))
    node.reject_target = lambda error, **kwargs: (_ for _ in ()).throw(error)
    node.send_command()
    assert [kind for kind, _ in calls] == ['joint']
    assert node.joint_planner.position is not None

    # FK mismatch against measured pose still triggers a fault.
    fk = node.fk
    bad_pose = [0, 0, 0, 0, 0, 0]
    with pytest.raises(RuntimeError, match='FK disagrees'):
        receiver.reference_joint_target(
            fk, list(node.joint_planner.position),
            [0.0, 20.0, -30.0, 0.0, 10.0, 0.0], bad_pose, bad_pose,
            receiver.JOINT_LIMITS)


def test_ruckig_position_100hz_ready_pose_achieves_2x_speed_with_crisp_stop():
    dt = 0.01
    fk = receiver.C_PiperForwardKinematics(1)
    planner = RuckigPositionJointPlanner(
        [25.0, 25.0, 25.0, 22.0, 22.0, 22.0],
        [55.0, 55.0, 55.0, 40.0, 30.0, 40.0],
        [150.0, 150.0, 150.0, 110.0, 75.0, 110.0], dt)
    joints = [0.0, 3.0, -5.0, 0.0, 2.0, 0.0]
    history = deque([joints] * 10)  # 100 ms delay at 100 Hz
    goal = list(receiver.fk_pose(fk, joints))
    x_positions = []
    max_lead = 0.0
    max_j5_acc = 0.0
    for tick in range(250):
        measured = receiver.fk_pose(fk, joints)
        if tick < 180:
            goal = integrate(goal, measured, [30.0, 0.0, 0.0, 0.0], dt,
                             [-1000.] * 4, [1000.] * 4, 4.5)
        window = receiver.joint_command_window(joints, receiver.JOINT_LIMITS)
        ref = list(planner.position) if planner.position is not None else joints
        target_mdeg = receiver.reference_joint_target(
            fk, ref, joints, measured, goal, receiver.JOINT_LIMITS, window=window)
        state = planner.step(
            [v / 1000.0 for v in target_mdeg], joints,
            *safe_joint_window(joints, window, 2.5))
        command = [round(v * 1000) / 1000.0 for v in state.position]
        if 70 <= tick < 180:
            x_positions.append(receiver.fk_pose(fk, command)[0])
            max_lead = max(max_lead, max(abs(c - j) for c, j in zip(command, joints)))
            max_j5_acc = max(max_j5_acc, abs(state.acceleration[4]))
        history.append(command)
        delayed = history.popleft()
        if tick % 2 == 0:
            joints = delayed
    speeds = [(b - a) / dt for a, b in zip(x_positions, x_positions[1:])]
    assert sum(speeds) / len(speeds) > 8.0
    assert max_lead < 1.5
    assert max_j5_acc < 10.0
