#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from collections import deque
from enum import Enum, auto
import socket
import struct
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node

from std_msgs.msg import Bool, Float64MultiArray, String
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState, Joy
from rclpy.qos import qos_profile_sensor_data

from piper_sdk.kinematics import C_PiperForwardKinematics
from .agx_adapter import AgxAdapter, BASELINE_LIMITS_RAD, FeedbackUnavailable, trace_can_sender
from .gravity_model import PiperGravityModel, check_gravity_sign_agreement
from .feedback_health import (
    ALTERNATE_IDS,
    FeedbackHealth,
    can_filter,
    unpack_can_frame,
)
from .piper_joy_pose_node import (
    HEIGHT_AXIS,
    HEIGHT_VALUE,
    IDLE_AXIS,
    JOY_DEADZONE,
    JOY_TIMEOUT,
    JOY_TOPIC,
    MODE_AXIS,
    MODE_VALUE,
)
from .runtime_paths import acquire_interface_lock, write_state_record
from .ruckig_joint_planner import (
    DEFAULT_SYNCHRONIZATION as PLANNER_DEFAULT_SYNC,
    DIRECT as PLANNER_DIRECT,
    PLANNER_CHOICES,
    RUCKIG_POSITION as PLANNER_RUCKIG_POSITION,
    RuckigPositionJointPlanner,
    RuckigVelocityJointPlanner,
    safe_joint_window,
)


# Piper preset, degrees. Official source:
# https://github.com/agilexrobotics/pyAgxArm/blob/master/pyAgxArm/api/constants.py
JOINT_LIMITS = [
    (-150.0, 150.0),
    (0.0, 180.0),
    (-170.0, 0.0),
    (-100.0, 100.0),
    (-70.0, 70.0),
    (-170.0, 170.0),
]

# Official MotionCtrl_2 move_mode values used by the control backends.
MOVE_P = 0x00
MOVE_J = 0x01
MOVE_MIT = 0x06
MIT_MODE_ENABLE = 0xAD
CONTROL_BACKENDS = {'move_j': MOVE_J, 'move_p': MOVE_P, 'mit': MOVE_MIT}
DEFAULT_MOVE_J_READY_JOINTS_DEG = [0.0, 3.0, -5.0, 0.0, 2.0, 0.0]
DEFAULT_MIT_KP = [14.0, 22.0, 22.0, 12.0, 18.0, 10.0]
DEFAULT_MIT_KD = [0.6, 0.7, 0.7, 0.6, 1.0, 0.6]
DEFAULT_MIT_KI = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
DEFAULT_MIT_INTEGRAL_LIMIT_NM = [0.50, 1.50, 1.50, 0.35, 0.60, 0.35]
DEFAULT_MIT_POS_KI = [2.0, 3.5, 3.5, 2.0, 2.0, 2.0]
DEFAULT_MIT_POS_TRIM_LIMIT_DEG = [1.0, 1.5, 1.5, 1.0, 1.5, 1.0]
DEFAULT_MIT_POS_DEADBAND_DEG = 0.03
DEFAULT_MIT_IDLE_KP_SCALE = 0.7
DEFAULT_MIT_IDLE_KD_SCALE = 0.5
DEFAULT_MIT_IDLE_DELAY_S = 0.5
DEFAULT_MIT_MAX_TORQUE_NM = [1.5, 7.0, 8.0, 2.0, 2.5, 1.0]
DEFAULT_MIT_JOINT_TORQUE_SCALES = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]
DEFAULT_MIT_TORQUE_OFFSETS_NM = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
DEFAULT_MIT_RAMP_DURATION_S = 0.6
DEFAULT_MIT_MAX_ENTRY_DRIFT_DEG = 5.0
LIMIT_RESPONSE_IDS = frozenset(
    (can_id, joint) for can_id in (0x473, 0x47C) for joint in range(1, 7))


class TrackingLeadExceeded(RuntimeError):
    """A target needs to be rebased against current feedback."""


class TargetStepExceeded(RuntimeError):
    """An individual target exceeds the allowed step."""


class TeleopState(Enum):
    INACTIVE = auto()
    WAITING = auto()
    HOMING = auto()
    J2_PAUSED = auto()
    READY = auto()
    FAULT = auto()


class LimitReadback:
    """Collect fresh per-axis responses on a dedicated SocketCAN socket."""

    def __init__(self, can_name):
        with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
            bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                           can_filter((0x473, 0x47C)))
            bus.bind((can_name,))
            bus.setblocking(False)
            self.bus = bus.dup()
        self.pending = set(LIMIT_RESPONSE_IDS)
        self.responses = {}

    def collect(self):
        for _ in range(32):
            try:
                can_id, size, data = unpack_can_frame(self.bus.recv(16))
            except BlockingIOError:
                break
            joint = data[0]
            if size != 8 or (can_id, joint) not in self.pending:
                continue
            if can_id == 0x473:
                high, low, speed = struct.unpack_from('>hhH', data, 1)
                valid = low < high and 0 < speed < 0x7fff
            else:
                acceleration = struct.unpack_from('>H', data, 1)[0]
                valid = 0 < acceleration < 0x7fff
            if not valid:
                raise RuntimeError(f'Invalid fresh firmware limit J{joint} CAN {can_id:#x}: {data.hex()}')
            self.pending.remove((can_id, joint))
            self.responses[(can_id, joint)] = data
        if self.pending:
            raise FeedbackUnavailable(f'Waiting for fresh firmware limits: {sorted(self.pending)}')

    def validate(self):
        """Validate the raw responses, not the SDK's aliased aggregate cache."""
        missing = sorted(LIMIT_RESPONSE_IDS - set(self.responses))
        if missing:
            raise FeedbackUnavailable(f'Missing raw firmware limit responses: {missing}')
        for joint in range(1, 7):
            data = self.responses[(0x473, joint)]
            high, low, speed = struct.unpack_from('>hhH', data, 1)
            if data[0] != joint or low >= high or not 0 < speed < 0x7fff:
                raise RuntimeError(f'Invalid raw firmware limit J{joint} CAN 0x473: {data.hex()}')
            data = self.responses[(0x47c, joint)]
            acceleration = struct.unpack_from('>H', data, 1)[0]
            if data[0] != joint or not 0 < acceleration < 0x7fff:
                raise RuntimeError(f'Invalid raw acceleration limit J{joint} CAN 0x47c: {data.hex()}')
        return {f'J{joint}': {
            'min_deg': struct.unpack_from('>h', self.responses[(0x473, joint)], 3)[0] / 10,
            'max_deg': struct.unpack_from('>h', self.responses[(0x473, joint)], 1)[0] / 10,
            'speed_raw': struct.unpack_from('>H', self.responses[(0x473, joint)], 5)[0],
            'acc_raw': struct.unpack_from('>H', self.responses[(0x47c, joint)], 1)[0],
        } for joint in range(1, 7)}

    def close(self):
        self.bus.close()


def validate_joint_angles(joints, limits=JOINT_LIMITS, margin=0.0, tolerance=0.0):
    if len(joints) != 6 or len(limits) != 6:
        raise RuntimeError('Expected six joint angles and limits')
    if not math.isfinite(tolerance) or tolerance < 0:
        raise ValueError('Joint limit tolerance must be finite and non-negative')
    violations = [
        f'J{i}={angle:.3f} deg, configured [{lo:.3f}, {hi:.3f}] deg, '
        f'margin={margin:.3f}, tolerance={tolerance:.3f}'
        for i, (angle, (lo, hi)) in enumerate(zip(joints, limits), 1)
        if not math.isfinite(angle)
        or not lo + margin - tolerance <= angle <= hi - margin + tolerance
    ]
    if violations:
        raise RuntimeError('Joint feedback outside configured limits: ' + '; '.join(violations))


def validate_move_j_ready_joints(values, limits):
    """Validate optional MOVE_J post-homing ready pose (all-zero disables stage 2)."""
    if (isinstance(values, (str, bytes))
            or not hasattr(values, '__len__') or len(values) != 6):
        raise ValueError('move_j_ready_joints_deg must contain six values')
    joints = []
    for value in values:
        if isinstance(value, bool):
            raise ValueError('move_j_ready_joints_deg values must be finite numbers')
        try:
            numeric = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(
                'move_j_ready_joints_deg values must be finite numbers') from exc
        if not math.isfinite(numeric):
            raise ValueError('move_j_ready_joints_deg values must be finite numbers')
        joints.append(numeric)
    if all(angle == 0.0 for angle in joints):
        return joints
    try:
        validate_joint_angles(joints, limits, margin=0.5)
    except RuntimeError as exc:
        raise ValueError(
            f'move_j_ready_joints_deg must be all-zero or stay at least 0.5 deg '
            f'inside teleop limits: {exc}') from exc
    return joints


def max_angular_delta(values, other):
    return max(abs((values[i] - other[i] + 180) % 360 - 180) for i in (3, 4, 5))


def check_target_step(values, previous, current, max_step, max_rotation,
                      max_tracking, max_tracking_rotation):
    distance = math.dist(values[:3], previous[:3])
    rotation = max_angular_delta(values, previous)
    tracking = math.dist(values[:3], current[:3])
    tracking_rotation = max_angular_delta(values, current)
    if distance > max_step or rotation > max_rotation:
        raise TargetStepExceeded(f'Target increment too large: {distance:.3f} mm, {rotation:.3f} deg')
    if tracking > max_tracking or tracking_rotation > max_tracking_rotation:
        raise TrackingLeadExceeded(f'Tracking error too large: {tracking:.3f} mm, {tracking_rotation:.3f} deg')


def limit_pose_increment(goal, previous, max_step, max_rotation):
    """Advance toward a teleop goal by one bounded pose increment."""
    delta = [goal[i] - previous[i] for i in range(3)]
    delta.extend(math.remainder(goal[i] - previous[i], 360.) for i in range(3, 6))
    scale = 1 / max(1., math.hypot(*delta[:3]) / max_step,
                    max(map(abs, delta[3:])) / max_rotation)
    return [value + scale * change for value, change in zip(previous, delta)]


def rpy_to_quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    cy, sy = math.cos(yaw/2), math.sin(yaw/2)

    return (
        sr*cp*cy - cr*sp*sy,
        cr*sp*cy + sr*cp*sy,
        cr*cp*sy - sr*sp*cy,
        cr*cp*cy + sr*sp*sy
    )


def pose_delta(goal, start):
    """Translation in mm and local rotation vector in degrees (base frame)."""
    def quaternion(pose):
        return np.array(rpy_to_quaternion(*map(math.radians, pose[3:])))
    a, b = quaternion(goal), quaternion(start)
    vector = b[3]*a[:3] - a[3]*b[:3] - np.cross(a[:3], b[:3])
    scalar = np.dot(a, b)
    if scalar < 0:
        vector = -vector
    length = np.linalg.norm(vector)
    angle = math.degrees(2 * math.atan2(length, abs(scalar)))
    return np.r_[np.subtract(goal[:3], start[:3]), vector * (angle / length if length else 0)]


def joint_command_window(joints, limits):
    """Reserve clearance while permitting retreat from within that clearance."""
    validate_joint_angles(joints, limits)
    return [(min(angle, low + .5), max(angle, high - .5))
            for angle, (low, high) in zip(joints, limits)]


def clearance_overtook_plan(command, previous, joints, window, limits, planner):
    """Only recover a small lag behind a retreating, feedback-defined edge."""
    if planner is None or previous is None:
        return False
    validate_joint_angles(command, limits)
    prior = [v / 1000 for v in previous]
    validate_joint_angles(prior, limits)
    overtaken = False
    for i, (lo, hi) in enumerate(window):
        q, last, measured = command[i], prior[i], joints[i]
        if lo <= q <= hi:
            continue
        # Both setpoints must be behind feedback, not moving toward the stop.
        if not (last <= q < lo == measured or last >= q > hi == measured):
            return False
        if abs(measured - last) > planner.max_velocity[i] * planner.dt:
            return False
        overtaken = True
    return overtaken


def fk_pose(fk, angles):
    return fk.CalFK(np.radians(angles))[-1]


def ik_step(fk, q, origin, measured, goal):
    columns = [pose_delta(fk_pose(fk, q + axis), origin) / .01 for axis in np.eye(6) * .01]
    jacobian = np.column_stack(columns)
    error = pose_delta(goal, measured)
    return np.linalg.solve(jacobian.T @ jacobian + .04 * np.eye(6), jacobian.T @ error)


def teleop_joint_step(fk, joints, measured, goal, limits, previous=None,
                      max_step_deg=0.2, max_lead_deg=0.501,
                      fk_mismatch_mm=2.0, fk_mismatch_deg=2.0, window=None):
    """Damped differential IK about fresh feedback on the current joint branch."""
    q = np.array(joints, dtype=float)
    origin = fk_pose(fk, q)
    mismatch = pose_delta(origin, measured)
    if (np.linalg.norm(mismatch[:3]) > fk_mismatch_mm
            or np.linalg.norm(mismatch[3:]) > fk_mismatch_deg):
        raise RuntimeError(
            f'Piper FK disagrees with measured end pose: '
            f'position_delta={mismatch[:3].tolist()}, '
            f'rotation_delta={mismatch[3:].tolist()}')
    step = ik_step(fk, q, origin, measured, goal)
    scale = 1 / max(1., np.max(np.abs(step)) / .5)
    if window is None:
        window = joint_command_window(q, limits)
    for position, delta, (low, high) in zip(q, step, window):
        if delta > 0:
            scale = min(scale, (high - position) / delta)
        elif delta < 0:
            scale = min(scale, (low - position) / delta)
    desired = q + scale * step
    origin_q = q if previous is None else np.asarray(previous) / 1000
    if np.max(np.abs(origin_q - q)) > max_lead_deg:
        raise TrackingLeadExceeded('Joint feedback departed from last teleop target')
    change = desired - origin_q
    result = np.round(
        origin_q + change / max(1., np.max(np.abs(change)) / max_step_deg), 3)
    validate_joint_angles(result, limits)
    return [int(round(value * 1000)) for value in result]


def predict_joint_target(fk, joints, measured, goal):
    """Differential-IK joint solution for a target pose about measured feedback."""
    q = np.array(joints, dtype=float)
    origin = fk_pose(fk, q)
    return q + ik_step(fk, q, origin, measured, goal)


def reference_joint_target(fk, reference_joints, joints, measured, goal, limits,
                           fk_mismatch_mm=2.0, fk_mismatch_deg=2.0, window=None):
    """Differential-IK joint target about the continuous planner reference state.

    Still verifies FK consistency against live measured feedback and bounds the
    result inside the feedback-based joint command window, while avoiding the
    0.5 deg delayed-feedback cap that throttles continuous Ruckig motion.
    """
    q_measured = np.array(joints, dtype=float)
    origin_measured = fk_pose(fk, q_measured)
    mismatch = pose_delta(origin_measured, measured)
    if (np.linalg.norm(mismatch[:3]) > fk_mismatch_mm
            or np.linalg.norm(mismatch[3:]) > fk_mismatch_deg):
        raise RuntimeError(
            f'Piper FK disagrees with measured end pose: '
            f'position_delta={mismatch[:3].tolist()}, '
            f'rotation_delta={mismatch[3:].tolist()}')
    q_ref = np.array(reference_joints, dtype=float)
    origin_ref = fk_pose(fk, q_ref)
    step = ik_step(fk, q_ref, origin_ref, origin_ref, goal)
    if window is None:
        window = joint_command_window(q_measured, limits)
    scale = 1.0
    for position, delta, (low, high) in zip(q_ref, step, window):
        if delta > 0:
            scale = min(scale, max(0.0, high - position) / delta)
        elif delta < 0:
            scale = min(scale, max(0.0, position - low) / (-delta))
    desired = [
        min(max(float(pos + scale * delta), low), high)
        for pos, delta, (low, high) in zip(q_ref, step, window)]
    validate_joint_angles(desired, limits)
    return [int(round(value * 1000)) for value in desired]


class PiperEndPoseNode(Node):

    def __init__(self):
        super().__init__("piper_end_pose_node")
        if not self.declare_parameter('control_enabled', False).value:
            raise ValueError('PiPER control requires control_enabled=true. '
                             'Use piper_can_observer for passive observation.')

        def parameter(name, default):
            return self.declare_parameter(name, default).value

        self.control_backend = parameter('control_backend', 'move_j')
        if self.control_backend not in CONTROL_BACKENDS:
            raise ValueError(f'Unknown control_backend: {self.control_backend!r}')
        self.move_j_planner = parameter('move_j_planner', PLANNER_DIRECT)
        if self.move_j_planner not in PLANNER_CHOICES:
            raise ValueError(f'Unknown move_j_planner: {self.move_j_planner!r}')
        action_name = parameter('trajectory_action', '')
        self.trajectory_joint_names = parameter(
            'trajectory_joint_names', [f'joint{i}' for i in range(1, 7)])
        self.trajectory = None
        self.trajectory_pending = None
        self.trajectory_goal = None
        self.trajectory_cancelled = False
        if action_name and self.control_backend != 'move_j':
            raise ValueError('trajectory_action is only supported by control_backend=move_j')
        if self.move_j_planner != PLANNER_DIRECT:
            if self.control_backend == 'move_p':
                raise ValueError(
                    f'move_j_planner={self.move_j_planner} requires control_backend=move_j or mit')
            if action_name:
                raise ValueError(
                    f'move_j_planner={self.move_j_planner} is not supported with trajectory_action')
        if action_name:
            names = self.trajectory_joint_names
            if len(names) != 6 or len(set(names)) != 6 or not all(names):
                raise ValueError('trajectory_joint_names must contain six distinct joint names')
            from rclpy.action import ActionClient
            from control_msgs.action import FollowJointTrajectory
            self.trajectory = ActionClient(self, FollowJointTrajectory, action_name)

        # Parameters
        self.can_name = parameter("can_name", "can1")
        self.move_p_tracking_mm = float(parameter('move_p_tracking_mm', 2.0))
        self.move_p_tracking_deg = float(parameter('move_p_tracking_deg', 2.0))
        self.move_p_settle_timeout = float(parameter('move_p_settle_timeout', 2.0))
        self.move_p_mode_interval = float(parameter('move_p_mode_interval', 0.0))
        ruckig_limits = (
            parameter('ruckig_max_velocity_deg_s', [25.0, 25.0, 25.0, 22.0, 22.0, 22.0]),
            parameter('ruckig_max_acceleration_deg_s2', [55.0, 55.0, 55.0, 40.0, 30.0, 40.0]),
            parameter('ruckig_max_jerk_deg_s3', [150.0, 150.0, 150.0, 110.0, 75.0, 110.0]))
        self.ruckig_synchronization = str(
            parameter('ruckig_synchronization', PLANNER_DEFAULT_SYNC))
        self.joint_margin_guard_deg = float(parameter('joint_margin_guard_deg', 0.0))
        self.joint_limit_tolerance_deg = float(
            parameter('joint_limit_tolerance_deg', 0.0))
        self.speed = int(parameter("speed_percent", 80))
        self.command_rate = float(parameter("command_rate", 50.0))
        self.state_rate = float(parameter("state_rate", 50.0))
        self.installation_pos = int(parameter("installation_pos", 0))
        self.max_step_mm = float(parameter("max_step_mm", 0.5))
        self.max_rotation_deg = float(parameter("max_rotation_deg", 0.5))
        self.max_tracking_mm = float(parameter("max_tracking_mm", 2.0))
        self.max_tracking_deg = float(parameter("max_tracking_deg", 2.0))
        self.max_joint_step_deg = float(parameter("max_joint_step_deg", 0.2))
        self.max_joint_lead_deg = float(parameter("max_joint_lead_deg", 0.501))
        self.max_joint_accel_deg_s2 = float(parameter("max_joint_accel_deg_s2", 0.0))
        self.fk_mismatch_mm = float(parameter("fk_mismatch_mm", 2.0))
        self.fk_mismatch_deg = float(parameter("fk_mismatch_deg", 2.0))
        self.target_frame = parameter("target_frame", "piper_base")
        self.command_timeout = float(parameter("command_timeout", 0.3))
        self.auto_enable_on_mode = parameter('auto_enable_on_mode', False)
        self.enable_timeout = float(parameter("enable_timeout", 5.0))
        self.move_j_homing_tolerance_deg = float(
            parameter('move_j_homing_tolerance_deg', 0.2))
        self.move_j_homing_settle_time = float(
            parameter('move_j_homing_settle_time', 0.5))
        self.move_j_homing_timeout = float(parameter('move_j_homing_timeout', 15.0))
        self.teleop_limits = [(max(lo, math.degrees(a)), min(hi, math.degrees(b)))
                              for (lo, hi), (a, b) in zip(JOINT_LIMITS, BASELINE_LIMITS_RAD)]
        self.move_j_ready_joints_deg = validate_move_j_ready_joints(
            parameter('move_j_ready_joints_deg', list(DEFAULT_MOVE_J_READY_JOINTS_DEG)),
            self.teleop_limits)
        self.mit_kp = [float(v) for v in parameter('mit_kp', list(DEFAULT_MIT_KP))]
        self.mit_kd = [float(v) for v in parameter('mit_kd', list(DEFAULT_MIT_KD))]
        self.mit_ki = [float(v) for v in parameter('mit_ki', list(DEFAULT_MIT_KI))]
        self.mit_integral_limit_nm = [
            float(v) for v in parameter(
                'mit_integral_limit_nm', list(DEFAULT_MIT_INTEGRAL_LIMIT_NM))]
        self.mit_pos_ki = [
            float(v) for v in parameter('mit_pos_ki', list(DEFAULT_MIT_POS_KI))]
        self.mit_pos_trim_limit_deg = [
            float(v) for v in parameter(
                'mit_pos_trim_limit_deg', list(DEFAULT_MIT_POS_TRIM_LIMIT_DEG))]
        self.mit_pos_deadband_deg = float(
            parameter('mit_pos_deadband_deg', DEFAULT_MIT_POS_DEADBAND_DEG))
        self.mit_idle_kp_scale = float(
            parameter('mit_idle_kp_scale', DEFAULT_MIT_IDLE_KP_SCALE))
        self.mit_idle_kd_scale = float(
            parameter('mit_idle_kd_scale', DEFAULT_MIT_IDLE_KD_SCALE))
        self.mit_ramp_duration_s = float(
            parameter('mit_ramp_duration_s', DEFAULT_MIT_RAMP_DURATION_S))
        self.mit_max_entry_drift_deg = float(
            parameter('mit_max_entry_drift_deg', DEFAULT_MIT_MAX_ENTRY_DRIFT_DEG))
        if (len(self.mit_kp) != 6
                or any(not math.isfinite(v) or not 0.0 <= v <= 500.0 for v in self.mit_kp)):
            raise ValueError('mit_kp must contain six values within [0.0, 500.0]')
        if (len(self.mit_kd) != 6
                or any(not math.isfinite(v) or not 0.0 <= v <= 5.0 for v in self.mit_kd)):
            raise ValueError('mit_kd must contain six values within [0.0, 5.0]')
        if (len(self.mit_ki) != 6
                or any(not math.isfinite(v) or not 0.0 <= v <= 100.0 for v in self.mit_ki)):
            raise ValueError('mit_ki must contain six values within [0.0, 100.0]')
        if (len(self.mit_integral_limit_nm) != 6
                or any(not math.isfinite(v) or not 0.0 <= v <= 2.0
                       for v in self.mit_integral_limit_nm)):
            raise ValueError('mit_integral_limit_nm must contain six values within [0.0, 2.0]')
        if (len(self.mit_pos_ki) != 6
                or any(not math.isfinite(v) or not 0.0 <= v <= 20.0 for v in self.mit_pos_ki)):
            raise ValueError('mit_pos_ki must contain six values within [0.0, 20.0]')
        if (len(self.mit_pos_trim_limit_deg) != 6
                or any(not math.isfinite(v) or not 0.0 <= v <= 3.0
                       for v in self.mit_pos_trim_limit_deg)):
            raise ValueError('mit_pos_trim_limit_deg must contain six values within [0.0, 3.0]')
        if (not math.isfinite(self.mit_pos_deadband_deg)
                or not 0.0 <= self.mit_pos_deadband_deg <= 0.5):
            raise ValueError('mit_pos_deadband_deg must be within [0.0, 0.5]')
        if (not math.isfinite(self.mit_idle_kp_scale)
                or not 0.2 <= self.mit_idle_kp_scale <= 1.0):
            raise ValueError('mit_idle_kp_scale must be within [0.2, 1.0]')
        if (not math.isfinite(self.mit_idle_kd_scale)
                or not 0.1 <= self.mit_idle_kd_scale <= 1.0):
            raise ValueError('mit_idle_kd_scale must be within [0.1, 1.0]')
        if (not math.isfinite(self.mit_ramp_duration_s)
                or not 0.0 <= self.mit_ramp_duration_s <= 5.0):
            raise ValueError('mit_ramp_duration_s must be within [0.0, 5.0]')
        if (not math.isfinite(self.mit_max_entry_drift_deg)
                or not 0.0 < self.mit_max_entry_drift_deg <= 20.0):
            raise ValueError('mit_max_entry_drift_deg must be within (0.0, 20.0]')
        self.gravity_model = PiperGravityModel(
            include_gripper=bool(parameter('mit_include_gripper', False)),
            payload_mass_kg=parameter('mit_payload_mass_kg', 0.0),
            com_up_m=parameter('mit_payload_com_up_m', 0.0),
            com_axial_m=parameter('mit_payload_com_axial_m', 0.0),
            com_lateral_m=parameter('mit_payload_com_lateral_m', 0.0),
            scale=parameter('mit_gravity_scale', 1.0),
            signs=parameter('mit_torque_signs', [1.0] * 6),
            joint_scales=parameter(
                'mit_joint_torque_scales', list(DEFAULT_MIT_JOINT_TORQUE_SCALES)),
            torque_offsets_nm=parameter(
                'mit_torque_offsets_nm', list(DEFAULT_MIT_TORQUE_OFFSETS_NM)),
            max_torque_nm=parameter('mit_max_torque_nm', list(DEFAULT_MIT_MAX_TORQUE_NM)),
        )

        for name in ('max_tracking_mm', 'max_tracking_deg', 'max_step_mm', 'max_rotation_deg',
                     'max_joint_step_deg', 'max_joint_lead_deg',
                     'fk_mismatch_mm', 'fk_mismatch_deg',
                     'move_j_homing_tolerance_deg', 'move_j_homing_timeout'):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name + ' must be finite and positive')
        if (not math.isfinite(self.move_j_homing_settle_time)
                or self.move_j_homing_settle_time < 0):
            raise ValueError('move_j_homing_settle_time must be finite and non-negative')

        if (not math.isfinite(self.max_joint_accel_deg_s2)
                or self.max_joint_accel_deg_s2 < 0):
            raise ValueError('max_joint_accel_deg_s2 must be finite and non-negative')

        if not 0 <= self.speed <= 100:
            raise ValueError("speed_percent must be 0-100")

        if self.command_timeout <= 0:
            raise ValueError("command_timeout must be positive")

        if self.command_rate <= 0 or self.state_rate <= 0:
            raise ValueError("Invalid timer frequency")
        for name, value in (
                ('move_p_tracking_mm', self.move_p_tracking_mm),
                ('move_p_tracking_deg', self.move_p_tracking_deg),
                ('move_p_settle_timeout', self.move_p_settle_timeout)):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name + ' must be finite and positive')
        for name in ('move_p_mode_interval', 'joint_margin_guard_deg'):
            value = getattr(self, name)
            if not math.isfinite(value) or value < 0:
                raise ValueError(name + ' must be finite and non-negative')
        if (not math.isfinite(self.joint_limit_tolerance_deg)
                or not 0.0 <= self.joint_limit_tolerance_deg <= 1.0):
            raise ValueError('joint_limit_tolerance_deg must be within [0.0, 1.0]')

        self.planner_dt = 1.0 / self.command_rate
        self.last_planner_time = None
        self.joint_planner = None
        planner_description = None
        if self.move_j_planner != PLANNER_DIRECT:
            planner_cls = (
                RuckigPositionJointPlanner
                if self.move_j_planner == PLANNER_RUCKIG_POSITION
                else RuckigVelocityJointPlanner)
            self.joint_planner = planner_cls(
                *ruckig_limits, self.planner_dt,
                synchronization=self.ruckig_synchronization)
            planner_description = (
                f'MOVE_J planner={self.move_j_planner}, dt={self.planner_dt:.4f}s, '
                f'sync={self.joint_planner.synchronization}, '
                f'max_velocity={self.joint_planner.max_velocity}, '
                f'max_acceleration={self.joint_planner.max_acceleration}, '
                f'max_jerk={self.joint_planner.max_jerk}')

        if self.installation_pos not in (0, 1, 2, 3):
            raise ValueError('pyAgxArm V189 installation_pos must be 0, 1, 2 or 3')
        self.can_tx_trace = deque(maxlen=1024)
        self.piper = AgxAdapter(self.can_name, self.can_tx_trace)
        self.fk = C_PiperForwardKinematics(1)
        self.feedback_health = FeedbackHealth(self.can_name)
        self.feedback_fault_kinds = set()
        self.had_standard_feedback = False
        try:
            self.piper.ConnectPort()
        except Exception:
            self.feedback_health.close()
            raise
        time.sleep(0.5)

        # Target is not sent until a valid ROS target arrives
        self.target = None
        self.teleop_blocked = True
        self.last_target_time = 0.0
        self.joint_trace = deque(maxlen=16)
        self.last_joint_command = None
        self.last_joint_velocity = None
        self.last_joint_send_time = None
        self.last_move_p_target = None
        self.move_p_target_since = None
        self.last_send_time = None
        self.last_move_j_refresh = float("-inf")
        self.last_move_p_mode_time = float("-inf")
        self.send_window_start = time.monotonic()
        self.send_window_count = 0
        self.max_send_gap = 0.0

        self.mode_active = False
        self.mode_armed = False
        self.mode_sticks_neutral = False
        self.limit_readback = None
        self.limits_verified = False
        self.tracking_rebases = deque(maxlen=3)
        self.mode_joy_time = float('-inf')
        self.feedback_wait_started = None
        self.enable_started = None
        self.last_enable_attempt = float('-inf')
        self.homing_started = None
        self.homing_settled_since = None
        self.homing_phase = None
        self.mit_hold_command = None
        self.mit_sign_verified = False
        self.mit_entry_started = None
        self.mit_integral_torque = [0.0] * 6
        self.mit_pos_trim_deg = [0.0] * 6
        self.mit_integral_time = None
        self.mit_idle_since = None
        self.teleop_state = TeleopState.INACTIVE

        # Publishers
        self.reject_pub = self.create_publisher(Bool, '/piper/teleop_target_rejected', 1)
        self.ready_pub = self.create_publisher(Bool, '/piper/teleop_ready', 1)
        self.mode_sub = self.create_subscription(
            Joy, JOY_TOPIC, self.mode_callback, qos_profile_sensor_data)
        self.enable_timer = self.create_timer(0.05, self.enable_tick)
        self.pose_pub = self.create_publisher(
            PoseStamped,
            "/piper/current_pose",
            10
        )

        self.euler_pub = self.create_publisher(
            Float64MultiArray,
            "/piper/current_pose_euler",
            10
        )

        self.joint_pub = self.create_publisher(
            JointState,
            "/piper/joint_states",
            10
        )

        self.status_pub = self.create_publisher(
            String,
            "/piper/arm_status",
            10
        )

        # Subscribers
        self.teleop_sub = self.create_subscription(
            Float64MultiArray, '/piper/teleop_target_pose_euler',
            self.teleop_callback, 1)
        self.stop_sub = self.create_subscription(
            Bool, '/piper/teleop_stop', self.stop_callback, 1)

        # Timers
        self.command_timer = self.create_timer(
            1.0 / self.command_rate,
            self.send_command
        )

        self.state_timer = self.create_timer(
            1.0 / self.state_rate,
            self.publish_state
        )

        self.get_logger().info(
            f"Piper connected: {self.can_name}"
        )

        self.get_logger().info(
            "Piper End Pose Control Node started."
        )

        self.get_logger().info(f'Waiting for fresh joystick; auto-enable={self.auto_enable_on_mode}')
        if planner_description is not None:
            self.get_logger().info(planner_description)

    def mode_callback(self, msg):
        valid = len(msg.axes) >= 8 and all(math.isfinite(v) for v in msg.axes)
        self.mode_sticks_neutral = valid and all(
            abs(v) <= JOY_DEADZONE for v in msg.axes[:4])
        requested = (valid and msg.axes[HEIGHT_AXIS] == HEIGHT_VALUE
                     and msg.axes[MODE_AXIS] == MODE_VALUE)
        now = time.monotonic()
        if not valid or now - self.mode_joy_time > JOY_TIMEOUT:
            self.mode_armed = False
        if valid and not requested:
            self.mode_armed = True
        active = requested and self.mode_armed and msg.axes[IDLE_AXIS] != 1.0
        reentry = active and not self.mode_active
        self.mode_joy_time = now if valid else float('-inf')
        if not active or reentry:
            self.limits_verified = False
            if self.limit_readback is not None:
                self.limit_readback.close()
                self.limit_readback = None
        if reentry:
            self.tracking_rebases.clear()
            self.joint_trace.clear()
            self.seed_time = None
            self.enable_started = now
            self.last_enable_attempt = float('-inf')
            self.feedback_wait_started = None
            self.homing_started = None
            self.homing_settled_since = None
            self.teleop_state = TeleopState.WAITING
            self.teleop_blocked = True
            self.clear_target()
            if self.use_move_p():
                self.get_logger().info('Arm mode entered: checking feedback before enable')
            else:
                self.get_logger().info(
                    'Arm mode entered: direct enable then zero-joint homing')
        if not active:
            self.leave_teleop()
        self.mode_active = active

    def mode_is_fresh(self):
        return self.mode_active and time.monotonic() - self.mode_joy_time <= JOY_TIMEOUT

    def reset_joint_planner(self):
        self.last_planner_time = None
        if self.joint_planner is not None:
            self.joint_planner.reset()

    def clear_target(self):
        self.target = None
        self.last_joint_command = None
        self.last_move_p_target = None
        self.move_p_target_since = None
        self.reset_joint_planner()
        if self.trajectory is not None and not self.trajectory_cancelled:
            self.cancel_trajectory()

    def leave_teleop(self):
        was_ready = self.teleop_state is TeleopState.READY
        if self.teleop_state is not TeleopState.FAULT:
            self.teleop_state = TeleopState.INACTIVE
        self.homing_started = None
        self.homing_settled_since = None
        self.homing_phase = None
        self.mit_hold_command = None
        self.mit_sign_verified = False
        self.mit_entry_started = None
        self.mit_integral_torque = [0.0] * 6
        self.mit_pos_trim_deg = [0.0] * 6
        self.mit_integral_time = None
        self.mit_idle_since = None
        self.teleop_blocked = True
        self.clear_target()
        if was_ready:
            self.ready_pub.publish(Bool(data=False))

    def latch_fault(self, error, context):
        if self.teleop_state is TeleopState.FAULT:
            return
        self.teleop_state = TeleopState.FAULT
        self.mode_armed = False
        self.teleop_blocked = True
        self.homing_started = None
        self.homing_settled_since = None
        self.homing_phase = None
        self.mit_hold_command = None
        self.mit_sign_verified = False
        self.clear_target()
        self.ready_pub.publish(Bool(data=False))
        kind = 'feedback unavailable' if isinstance(error, FeedbackUnavailable) else 'control fault'
        self.get_logger().error(f'Teleop locked ({kind}, {context}): {error}; '
                                'leave arm mode before re-entry')

    def require_feedback(self, ids, name, timeout=.5):
        stale = self.feedback_health.stale_ids(ids, timeout)
        if stale:
            raise FeedbackUnavailable(
                f'{name} frames missing/stale: ' + ','.join(hex(i) for i in stale)
                + f'; monitor={self.feedback_health.diagnostics(stale)}')

    def check_feedback_family(self):
        if self.feedback_health.groups_seen_within(
                ((0x3a0,), ALTERNATE_IDS[1:4]), .5):
            raise FeedbackUnavailable('Alternate PiPER feedback 0x3A* detected')

    def save_feedback_fault(self, error):
        kind = 'alternate' if 'Alternate PiPER feedback' in str(error) else 'stale'
        if kind in self.feedback_fault_kinds:
            return
        self.feedback_fault_kinds.add(kind)
        now = time.monotonic_ns()
        evidence = {
            'kind': kind,
            'error': str(error),
            'monotonic_ns': now,
            'feedback': self.feedback_health.diagnostics(
                (*range(0x2a1, 0x2a8), *ALTERNATE_IDS)),
            'joint_trace_s_measured_deg_command_mdeg': list(self.joint_trace),
            'sdk_send_columns': ['monotonic_ns', 'can_id', 'payload_hex', 'host_result'],
            'sdk_sends': list(self.can_tx_trace),
        }
        try:
            path = write_state_record('can-fault', evidence)
            self.get_logger().error(f'CAN fault recorded in {path}')
        except OSError as exc:
            self.get_logger().error(f'Could not save CAN fault record: {exc}')

    def validate_feedback_joint_limits(self, joints, margin=0.0):
        tolerance = self.joint_limit_tolerance_deg
        validate_joint_angles(joints, margin=margin, tolerance=tolerance)
        if tolerance > 0:
            outside = [
                f'J{i}={angle:.3f}'
                for i, (angle, (lo, hi)) in enumerate(zip(joints, JOINT_LIMITS), 1)
                if not lo <= angle <= hi
            ]
            if outside:
                self.get_logger().warning(
                    f'Joint feedback outside nominal limits within '
                    f'{tolerance:.3f} deg startup tolerance: ' + ', '.join(outside),
                    throttle_duration_sec=2.0)

    def check_enable_feedback(self):
        self.check_feedback_family()
        # Entry always requires independently decoded CAN responses for every axis.
        if not self.limits_verified:
            self.verify_entry_limits()
        raw = self.get_pose_raw()
        joints = self.get_joint_angles()
        # Joint range validation is caller-controlled: MOVE_J initial homing
        # intentionally starts from a slightly out-of-limit (for example J2<0)
        # pose, while READY/teleop paths still validate the same feedback.
        status = self.piper.GetArmStatus()
        age = time.time() - status.time_stamp
        self.require_feedback([0x2A1], 'Arm status')
        if not 0 <= age <= 0.5:
            raise FeedbackUnavailable('Arm status feedback timeout')
        if int(status.arm_status.arm_status) != 0:
            raise RuntimeError(f'Arm status abnormal: {status.arm_status.arm_status}')
        if int(status.arm_status.err_code) != 0:
            raise RuntimeError(f'Arm error code: {status.arm_status.err_code}')
        drivers = self.piper.GetArmLowSpdInfoMsgs()
        self.require_feedback(range(0x261, 0x267), 'Motor driver', timeout=1.0)
        if not 0 <= time.time() - drivers.time_stamp <= 1.0:
            raise FeedbackUnavailable('Motor driver feedback timeout')
        for i in range(1, 7):
            motor = getattr(drivers, f'motor_{i}')
            if motor.can_id != 0x260 + i:
                raise RuntimeError(f'Missing motor {i} feedback')
            if any(getattr(motor.foc_status, flag) for flag in (
                    'driver_overcurrent', 'driver_overheating', 'collision_status',
                    'driver_error_status', 'stall_status')):
                raise RuntimeError(f'Motor {i} driver fault')
        return raw, joints, status

    def use_move_p(self):
        return self.control_backend == 'move_p'

    def use_mit(self):
        return getattr(self, 'control_backend', 'move_j') == 'mit'

    def expected_move_mode(self):
        return CONTROL_BACKENDS[getattr(self, 'control_backend', 'move_j')]

    def require_control_mode(self, arm_status=None):
        arm = arm_status if arm_status is not None else self.piper.GetArmStatus().arm_status
        expected = self.expected_move_mode()
        if (int(arm.ctrl_mode) != 1 or int(arm.mode_feed) != expected
                or int(arm.teach_status) != 0):
            raise RuntimeError(
                f'PiPER left CAN {self.control_backend.upper()} during teleoperation: '
                f'ctrl_mode={int(arm.ctrl_mode)}, mode_feed={int(arm.mode_feed)}, '
                f'teach_status={int(arm.teach_status)}, expected_move_mode={expected:#04x}')

    def hold_pose(self, hold):
        if self.use_move_p():
            self.piper.MotionCtrl_2(1, MOVE_P, self.speed, 0, 0, self.installation_pos)
            self.piper.EndPoseCtrl(*hold)
        else:
            self.piper.JointCtrl(*hold)

    def prepare_control_mode(self, enabled, status=None):
        if self.trajectory is not None:
            return all(enabled) and self.trajectory.server_is_ready()
        if status is None:
            status = self.piper.GetArmStatus()
        control = int(status.arm_status.ctrl_mode)
        if control not in (0, 1) or int(status.arm_status.teach_status) != 0:
            raise RuntimeError("Exit Piper teaching/playback before CAN teleoperation")
        expected = MOVE_P if self.use_move_p() else MOVE_J
        in_mode = control == 1 and int(status.arm_status.mode_feed) == expected
        if not self.use_move_p():
            # MOVE_J startup is enable -> MOVE_J -> zero homing; it does not
            # hold or validate the initial measured joints.
            return all(enabled) and in_mode
        if all(enabled):
            if in_mode:
                return True
            # Official MOVE_P examples switch mode after enabling. Hold the
            # freshly measured pose and wait for mode_feed to confirm it.
            self.hold_pose(self.get_pose_raw())
            return False
        if any(enabled):
            return False
        if not in_mode and self.seed_time is not None:
            return False
        hold = self.get_pose_raw()
        if self.seed_time is None:
            self.hold_pose(hold)
            self.seed_time = time.time()
            return False
        if status.time_stamp <= self.seed_time:
            return False
        # Refresh the hold target from the supported arm immediately before enable.
        self.hold_pose(hold)
        return True

    def prepare_joint_mode(self, enabled):
        """Backward-compatible alias for prepare_control_mode."""
        return self.prepare_control_mode(enabled)

    def verify_entry_limits(self):
        if self.limits_verified:
            return
        if self.limit_readback is None:
            self.limit_readback = LimitReadback(self.can_name)
            self.piper.SearchAllMotorMaxAngleSpd()
            self.piper.SearchAllMotorMaxAccLimit()
        self.limit_readback.collect()
        limits = self.limit_readback.validate()
        self.get_logger().info(f'Fresh raw firmware limits verified: {limits}')
        self.limit_readback.close()
        self.limit_readback = None
        self.limits_verified = True

    def enable_tick(self):
        if not self.mode_is_fresh():
            self.leave_teleop()
        elif self.teleop_state in (TeleopState.WAITING, TeleopState.READY, TeleopState.J2_PAUSED):
            try:
                self.check_session()
            except FeedbackUnavailable as exc:
                now = time.monotonic()
                if self.feedback_wait_started is None:
                    self.feedback_wait_started = now
                if (self.teleop_state is not TeleopState.WAITING or now - self.feedback_wait_started
                        >= self.get_parameter('enable_timeout').value):
                    self.latch_fault(exc, 'readiness check')
            except Exception as exc:
                self.latch_fault(exc, 'readiness check')
        self.ready_pub.publish(Bool(data=self.teleop_state is TeleopState.READY))

    def check_session(self):
        if self.teleop_state is TeleopState.WAITING and not self.mode_sticks_neutral:
            self.enable_started = time.monotonic()
            return
        self.verify_entry_limits()
        _, joints, status = self.check_enable_feedback()
        if self.use_move_p() or self.teleop_state is TeleopState.READY:
            self.validate_feedback_joint_limits(joints)
        enabled = self.piper.GetArmEnableStatus()
        if len(enabled) != 6:
            raise FeedbackUnavailable('Incomplete drive enable feedback')
        if self.teleop_state is TeleopState.J2_PAUSED:
            if not all(enabled):
                raise RuntimeError('Motor enable lost while waiting for J2')
            self.require_control_mode(status.arm_status)
            self.check_j2_recovery(joints)
            return
        if not self.use_move_p() and self.trajectory is None:
            self.check_move_j_entry(enabled, status)
            if self.teleop_state is TeleopState.READY:
                self.pause_for_negative_j2(joints, status)
            self.feedback_wait_started = None
            return
        if all(enabled):
            if not self.prepare_control_mode(enabled, status):
                raise FeedbackUnavailable('Waiting for trajectory controller')
            if self.teleop_state is TeleopState.WAITING:
                self.get_logger().info('Six motors enabled; teleoperation ready')
            self.teleop_state = TeleopState.READY
        elif self.teleop_state is TeleopState.READY:
            raise RuntimeError('Motor enable lost')
        elif time.monotonic() - self.enable_started > self.get_parameter('enable_timeout').value:
            raise RuntimeError('Enable timed out')
        elif self.trajectory is None and self.auto_enable_on_mode:
            # Avoid re-sending MotionCtrl/EndPose/EnableArm every 50 ms while
            # drive feedback catches up; that stream can delay enable or
            # trigger a controller restart (which then reports 0x3A* feedback).
            now = time.monotonic()
            if now - self.last_enable_attempt >= 0.5:
                self.last_enable_attempt = now
                if any(enabled):
                    # Some drives enabled and some not: retry enable without
                    # prepare_control_mode, which refuses partially enabled arms
                    # and would otherwise leave the arm stuck in WAITING forever.
                    self.piper.EnableArm(7, 0x02)
                elif self.prepare_control_mode(enabled, status):
                    self.piper.EnableArm(7, 0x02)
        self.feedback_wait_started = None

    def pause_for_negative_j2(self, joints, status):
        """Pause local MOVE_J only. Never clamp a negative reading into an IK input."""
        if self.use_move_p() or self.trajectory is not None or not joints[1] < 0:
            return False
        self.require_control_mode(status.arm_status)
        # Observation only: the command window and IK limits remain strict.
        observation_limits = list(self.teleop_limits)
        observation_limits[1] = (-min(.05, self.joint_limit_tolerance_deg), observation_limits[1][1])
        validate_joint_angles(joints, observation_limits)
        self.j2_pause_started = time.monotonic()
        self.j2_low = joints[1]
        self.j2_recovered_at = None
        self.teleop_state = TeleopState.J2_PAUSED
        self.teleop_blocked = True
        self.clear_target()
        self.ready_pub.publish(Bool(data=False))
        self.get_logger().warning(
            f'J2={joints[1]:.3f} deg: motion paused; release input and wait for feedback')
        return True

    def check_j2_recovery(self, joints):
        now = time.monotonic()
        if self.j2_recovered_at is None and now - self.j2_pause_started >= .2:
            raise RuntimeError(f'J2 recovery timed out: {joints[1]:.3f} deg')
        if joints[1] < 0:
            if self.j2_recovered_at is not None:
                raise RuntimeError(f'J2 negative feedback recurred: {joints[1]:.3f} deg')
            observation_limits = list(self.teleop_limits)
            observation_limits[1] = (self.j2_low, observation_limits[1][1])
            validate_joint_angles(joints, observation_limits)
            self.j2_low = joints[1]
            return
        validate_joint_angles(joints, self.teleop_limits)
        if self.j2_recovered_at is None:
            self.j2_recovered_at = now
        elif (now - self.j2_recovered_at >= .1 and self.mode_sticks_neutral
              and self.mode_joy_time > self.j2_recovered_at):
            self.require_feedback([0x2A5], 'J2 recovery', timeout=.05)
            self.teleop_state = TeleopState.READY
            self.get_logger().info('J2 feedback recovered; centered, waiting for new input')

    def check_move_j_entry(self, enabled, status):
        """Direct official enable, then hand off to zero-joint homing."""
        now = time.monotonic()
        if all(enabled):
            if self.teleop_state is TeleopState.READY:
                self.require_control_mode(status.arm_status)
                return
            if self.teleop_state is TeleopState.WAITING:
                self.teleop_state = TeleopState.HOMING
                self.homing_phase = 'zero'
                self.homing_started = now
                self.homing_settled_since = None
                self.last_move_j_refresh = float('-inf')
                self.teleop_blocked = True
                self.get_logger().info(
                    f'Six motors enabled; homing all joints to zero at '
                    f'speed_percent={self.speed}')
            return
        if self.teleop_state is TeleopState.READY:
            raise RuntimeError('Motor enable lost')
        if now - self.enable_started > self.get_parameter('enable_timeout').value:
            raise RuntimeError('Enable timed out')
        if self.auto_enable_on_mode and now - self.last_enable_attempt >= 0.5:
            # Retry all-disabled and partially enabled arms without seeding a
            # hold pose; initial zero-joint homing follows enable confirmation.
            self.last_enable_attempt = now
            self.piper.EnableArm(7, 0x02)

    def verify_mit_gravity_sign(self, joints):
        high_spd = self.piper.GetArmHighSpdInfoMsgs()
        measured = [float(getattr(high_spd, f'motor_{i}').torque) for i in range(1, 7)]
        raw_model = self.gravity_model.raw_torques_deg(joints)
        t_ff = self.gravity_model.torques_deg(joints)
        self.get_logger().info(
            f'MIT gravity check at startup pose: '
            f'measured_Nm={[round(v, 3) for v in measured]}, '
            f'raw_model_Nm={[round(v, 3) for v in raw_model]}, '
            f't_ff_Nm={[round(v, 3) for v in t_ff]}')
        if self.gravity_model.scale > 0.0:
            check_gravity_sign_agreement(measured, raw_model)
            check_gravity_sign_agreement(measured, t_ff)

    def check_mit_hold_drift(self, joints, hold_mdeg, ramp=1.0):
        max_drift = float(getattr(self, 'mit_max_entry_drift_deg', DEFAULT_MIT_MAX_ENTRY_DRIFT_DEG))
        hold_deg = [value / 1000.0 for value in hold_mdeg]
        drift = [j - h for j, h in zip(joints, hold_deg)]
        worst = max(abs(d) for d in drift)
        if worst > max_drift:
            torques = self.gravity_model.torques_deg(hold_deg, ramp=ramp)
            raise RuntimeError(
                f'MIT hold drift {worst:.3f} deg exceeded {max_drift:.1f} deg: '
                f'hold_deg={[round(v, 3) for v in hold_deg]}, '
                f'measured_deg={[round(v, 3) for v in joints]}, '
                f'drift_deg={[round(v, 3) for v in drift]}, '
                f't_ff_Nm={[round(v, 3) for v in torques]}')
        return drift

    def reset_mit_integral(self):
        self.mit_integral_torque = [0.0] * 6
        self.mit_pos_trim_deg = [0.0] * 6
        self.mit_integral_time = None
        self.mit_idle_since = None

    def mit_gains_for_hold(self, now, idle=False):
        """Smoothly relax kp/kd when stationary to cut AC ripple buzz and J5 heat."""
        if not idle or now is None:
            self.mit_idle_since = None
            return self.mit_kp, self.mit_kd
        if getattr(self, 'mit_idle_since', None) is None:
            self.mit_idle_since = now
            return self.mit_kp, self.mit_kd
        elapsed = max(0.0, now - self.mit_idle_since)
        if elapsed <= DEFAULT_MIT_IDLE_DELAY_S:
            return self.mit_kp, self.mit_kd
        alpha = min(1.0, (elapsed - DEFAULT_MIT_IDLE_DELAY_S) / 0.5)
        kp_scale = 1.0 - (1.0 - float(getattr(self, 'mit_idle_kp_scale', DEFAULT_MIT_IDLE_KP_SCALE))) * alpha
        kd_scale = 1.0 - (1.0 - float(getattr(self, 'mit_idle_kd_scale', DEFAULT_MIT_IDLE_KD_SCALE))) * alpha
        return [v * kp_scale for v in self.mit_kp], [v * kd_scale for v in self.mit_kd]

    def bumpless_mit_handoff(self, previous_hold_mdeg, new_command_mdeg):
        """Preserve exact motor p_des across a tap rebase so holding torque never drops."""
        if previous_hold_mdeg is None:
            return
        pos_limits = getattr(self, 'mit_pos_trim_limit_deg', None)
        if pos_limits:
            pos_trim = getattr(self, 'mit_pos_trim_deg', None)
            if pos_trim is None or len(pos_trim) != 6:
                pos_trim = [0.0] * 6
                self.mit_pos_trim_deg = pos_trim
            for i in range(6):
                if pos_limits[i] <= 0.0:
                    continue
                delta_deg = (previous_hold_mdeg[i] - new_command_mdeg[i]) / 1000.0
                pos_trim[i] = max(-pos_limits[i], min(pos_limits[i], pos_trim[i] + delta_deg))
            return
        limits = getattr(self, 'mit_integral_limit_nm', None)
        if not limits:
            return
        integral = getattr(self, 'mit_integral_torque', None)
        if integral is None or len(integral) != 6:
            integral = [0.0] * 6
            self.mit_integral_torque = integral
        for i in range(6):
            if limits[i] <= 0.0:
                continue
            delta_rad = math.radians((previous_hold_mdeg[i] - new_command_mdeg[i]) / 1000.0)
            updated = integral[i] + self.mit_kp[i] * delta_rad
            integral[i] = max(-limits[i], min(limits[i], updated))

    def compute_mit_command(self, target_deg, measured_deg, now, ramp=1.0, ki_scale=1.0):
        """Return (trimmed_p_des_mdeg, feedforward_torques_nm) with outer-loop integral trim."""
        base_ff = self.gravity_model.torques_deg(target_deg, ramp=ramp)
        last_time = getattr(self, 'mit_integral_time', None)
        dt = 0.0 if last_time is None else min(0.05, max(0.0, now - last_time))
        self.mit_integral_time = now

        pos_ki = getattr(self, 'mit_pos_ki', None)
        pos_limits = getattr(self, 'mit_pos_trim_limit_deg', None)
        pos_trim = getattr(self, 'mit_pos_trim_deg', None)
        if pos_trim is None or len(pos_trim) != 6:
            pos_trim = [0.0] * 6
            self.mit_pos_trim_deg = pos_trim
        deadband = float(getattr(self, 'mit_pos_deadband_deg', DEFAULT_MIT_POS_DEADBAND_DEG))
        eff_ki = ramp * float(ki_scale)
        if pos_ki and pos_limits and dt > 0.0 and eff_ki > 0.0:
            for i in range(6):
                if pos_ki[i] > 0.0 and pos_limits[i] > 0.0:
                    err_deg = target_deg[i] - measured_deg[i]
                    if abs(err_deg) <= deadband:
                        continue
                    effective_err = math.copysign(abs(err_deg) - deadband, err_deg)
                    updated = pos_trim[i] + pos_ki[i] * eff_ki * effective_err * dt
                    pos_trim[i] = max(-pos_limits[i], min(pos_limits[i], updated))
        trimmed_mdeg = []
        for deg, trim, (lo, hi) in zip(target_deg, pos_trim, self.teleop_limits):
            clamped = max(lo, min(hi, deg + trim))
            trimmed_mdeg.append(int(round(clamped * 1000.0)))

        ki = getattr(self, 'mit_ki', None)
        limits = getattr(self, 'mit_integral_limit_nm', None)
        integral = getattr(self, 'mit_integral_torque', None)
        if integral is None or len(integral) != 6:
            integral = [0.0] * 6
            self.mit_integral_torque = integral
        if ki and limits and dt > 0.0 and eff_ki > 0.0:
            for i in range(6):
                if ki[i] > 0.0 and limits[i] > 0.0:
                    err_rad = math.radians(target_deg[i] - measured_deg[i])
                    updated = integral[i] + ki[i] * eff_ki * err_rad * dt
                    integral[i] = max(-limits[i], min(limits[i], updated))
        torques = [
            max(-lim, min(lim, ff + trim))
            for ff, trim, lim in zip(base_ff, integral, self.gravity_model.max_torque_nm)
        ]
        return trimmed_mdeg, torques

    def send_mit_hold(self, hold_mdeg, joints=None, now=None, ramp=1.0, idle=False, ki_scale=1.0):
        hold_deg = [value / 1000.0 for value in hold_mdeg]
        validate_joint_angles(hold_deg, self.teleop_limits)
        if joints is not None and now is not None:
            p_des_mdeg, torques = self.compute_mit_command(
                hold_deg, joints, now, ramp=ramp, ki_scale=ki_scale)
        else:
            p_des_mdeg = hold_mdeg
            torques = self.gravity_model.torques_deg(hold_deg, ramp=ramp)
        kps, kds = self.mit_gains_for_hold(now, idle=idle)
        self.piper.MitCtrl(p_des_mdeg, [0.0] * 6, kps, kds, torques)
        return torques

    def homing_tick(self):
        """Stream zero joint targets, optional ready pose, and MIT entry until settled."""
        _, joints, status = self.check_enable_feedback()
        enabled = self.piper.GetArmEnableStatus()
        if len(enabled) != 6:
            raise FeedbackUnavailable('Incomplete drive enable feedback')
        phase = getattr(self, 'homing_phase', None) or 'zero'
        phase_label = {
            'zero': 'zero homing',
            'ready': 'ready-pose move',
            'mit_setup': 'MIT mode entry',
            'mit_settle': 'MIT hold settle',
        }.get(phase, 'zero homing')
        if not all(enabled):
            raise RuntimeError(f'Motor enable lost during {phase_label}')
        arm = status.arm_status
        control = int(arm.ctrl_mode)
        if control not in (0, 1) or int(arm.teach_status) != 0:
            raise RuntimeError('Exit Piper teaching/playback before CAN teleoperation')
        now = time.monotonic()
        if self.homing_started is not None:
            elapsed = now - self.homing_started
            if elapsed > self.move_j_homing_timeout:
                raise RuntimeError(
                    f'{phase_label.capitalize()} timed out after {elapsed:.1f} s: '
                    f'joints_deg={[round(value, 3) for value in joints]}')
        ready_joints = getattr(self, 'move_j_ready_joints_deg', None) or [0.0] * 6
        if phase == 'mit_setup':
            if not getattr(self, 'mit_sign_verified', False):
                self.verify_mit_gravity_sign(joints)
                self.mit_sign_verified = True
            in_mode = control == 1 and int(arm.mode_feed) == MOVE_MIT
            if not in_mode or now - self.last_move_j_refresh >= .1:
                self.piper.MotionCtrl_2(
                    1, MOVE_MIT, 0, MIT_MODE_ENABLE, 0, self.installation_pos)
                self.last_move_j_refresh = now
            if not in_mode:
                return
            validate_joint_angles(joints, self.teleop_limits)
            hold_mdeg = [int(round(value * 1000)) for value in joints]
            ramp_dur = float(getattr(self, 'mit_ramp_duration_s', DEFAULT_MIT_RAMP_DURATION_S))
            self.mit_hold_command = list(hold_mdeg)
            self.mit_entry_started = now
            self.reset_mit_integral()
            if ramp_dur > 0.0:
                # Apply full sign-verified gravity feedforward immediately so MOVE_J -> MIT
                # does not dip, and hold integral frozen briefly before trimming static residual.
                self.send_mit_hold(hold_mdeg, joints=joints, now=now, ramp=1.0, ki_scale=0.0)
                self.homing_phase = 'mit_settle'
                self.homing_started = now
                self.get_logger().info(
                    f'MIT mode confirmed; settling hold over {ramp_dur:.2f}s '
                    f'(hold_deg={[round(v / 1000.0, 3) for v in hold_mdeg]})')
                return
            self.send_mit_hold(hold_mdeg, joints=joints, now=now, ramp=1.0)
            self.teleop_state = TeleopState.READY
            self.last_joint_command = list(hold_mdeg)
            self.last_joint_velocity = [0.0] * 6
            self.last_joint_send_time = now
            self.reset_joint_planner()
            self.teleop_blocked = True
            self.homing_started = None
            self.homing_settled_since = None
            self.homing_phase = None
            self.get_logger().info(
                f'MIT mode active with gravity compensation; teleoperation ready '
                f'(joints_deg={[round(value, 3) for value in joints]})')
            self.ready_pub.publish(Bool(data=True))
            return
        if phase == 'mit_settle':
            if control != 1 or int(arm.mode_feed) != MOVE_MIT:
                raise RuntimeError('PiPER left CAN MIT during hold settle')
            ramp_dur = float(getattr(self, 'mit_ramp_duration_s', DEFAULT_MIT_RAMP_DURATION_S))
            elapsed = max(0.0, now - self.mit_entry_started)
            # Keep full verified gravity feedforward from frame 1; freeze ki during the
            # first 0.15 s mode-switch transient so integral never winds up and overshoots.
            ki_scale = 0.0 if elapsed < 0.15 else min(1.0, (elapsed - 0.15) / max(0.15, ramp_dur - 0.15))
            drift = self.check_mit_hold_drift(joints, self.mit_hold_command, ramp=1.0)
            torques = self.send_mit_hold(
                self.mit_hold_command, joints=joints, now=now, ramp=1.0, ki_scale=ki_scale)
            if elapsed < ramp_dur:
                return
            high_spd = self.piper.GetArmHighSpdInfoMsgs()
            measured = [float(getattr(high_spd, f'motor_{i}').torque) for i in range(1, 7)]
            hold_deg = [value / 1000.0 for value in self.mit_hold_command]
            p_trim = list(getattr(self, 'mit_pos_trim_deg', [0.0] * 6))
            self.teleop_state = TeleopState.READY
            self.last_joint_command = list(self.mit_hold_command)
            self.last_joint_velocity = [0.0] * 6
            self.last_joint_send_time = now
            self.reset_joint_planner()
            self.teleop_blocked = True
            self.homing_started = None
            self.homing_settled_since = None
            self.homing_phase = None
            self.get_logger().info(
                f'MIT settled ({elapsed:.2f}s): '
                f'hold_deg={[round(v, 3) for v in hold_deg]}, '
                f'settled_deg={[round(v, 3) for v in joints]}, '
                f'drift_deg={[round(v, 3) for v in drift]}, '
                f'p_trim_deg={[round(v, 3) for v in p_trim]}, '
                f't_ff_Nm={[round(v, 3) for v in torques]}, '
                f'measured_Nm={[round(v, 3) for v in measured]}')
            self.ready_pub.publish(Bool(data=True))
            return
        in_mode = control == 1 and int(arm.mode_feed) == MOVE_J
        if not in_mode or now - self.last_move_j_refresh >= .1:
            self.piper.MotionCtrl_2(
                1, MOVE_J, self.speed, 0, 0, self.installation_pos)
            self.last_move_j_refresh = now
        if not in_mode:
            # Follow the official enable -> mode -> target order; wait for the
            # controller to report MOVE_J before streaming JointCtrl targets.
            self.homing_settled_since = None
            return
        target_deg = ready_joints if phase == 'ready' else [0.0] * 6
        target_mdeg = [int(round(value * 1000)) for value in target_deg]
        self.piper.JointCtrl(*target_mdeg)
        if all(abs(measured - target) <= self.move_j_homing_tolerance_deg
               for measured, target in zip(joints, target_deg)):
            if self.homing_settled_since is None:
                self.homing_settled_since = now
            elif now - self.homing_settled_since >= self.move_j_homing_settle_time:
                if phase == 'zero' and any(angle != 0.0 for angle in ready_joints):
                    self.homing_phase = 'ready'
                    self.homing_started = now
                    self.homing_settled_since = None
                    self.get_logger().info(
                        f'Zero homing complete; moving to ready pose '
                        f'{ready_joints} deg at speed_percent={self.speed}')
                    return
                if phase == 'ready':
                    validate_joint_angles(joints, self.teleop_limits)
                if self.use_mit():
                    self.homing_phase = 'mit_setup'
                    self.mit_sign_verified = False
                    self.homing_started = now
                    self.homing_settled_since = None
                    self.last_move_j_refresh = float('-inf')
                    self.get_logger().info(
                        'Startup pose settled; verifying static gravity torque and switching to MIT mode')
                    return
                self.teleop_state = TeleopState.READY
                self.last_joint_command = list(target_mdeg)
                self.last_joint_velocity = [0.0] * 6
                self.last_joint_send_time = now
                self.reset_joint_planner()
                self.teleop_blocked = True
                self.homing_started = None
                self.homing_settled_since = None
                self.homing_phase = None
                done_label = 'Ready pose reached' if phase == 'ready' else 'Zero homing complete'
                self.get_logger().info(
                    f'{done_label}; teleoperation ready '
                    f'(joints_deg={[round(value, 3) for value in joints]})')
                self.ready_pub.publish(Bool(data=True))
                return
        else:
            self.homing_settled_since = None

    def get_pose_raw(self):
        msg = self.piper.GetArmEndPoseMsgs()
        self.require_feedback(range(0x2A2, 0x2A5), 'End pose')
        if not 0 <= time.time() - msg.time_stamp <= 0.5:
            raise FeedbackUnavailable("End-pose feedback timeout")
        p = msg.end_pose
        return [int(p.X_axis), int(p.Y_axis), int(p.Z_axis),
                int(p.RX_axis), int(p.RY_axis), int(p.RZ_axis)]

    def get_joint_angles(self):
        msg = self.piper.GetArmJointMsgs()
        self.require_feedback(range(0x2A5, 0x2A8), 'Joint')
        if not 0 <= time.time() - msg.time_stamp <= 0.5:
            raise FeedbackUnavailable("Joint feedback timeout")
        j = msg.joint_state
        return [v / 1000.0 for v in
                (j.joint_1, j.joint_2, j.joint_3, j.joint_4, j.joint_5, j.joint_6)]

    def check_ready(self):
        enabled = self.piper.GetArmEnableStatus()

        if len(enabled) != 6 or not all(enabled):
            raise RuntimeError(
                "Six Piper motors are not all enabled"
            )

        raw, joints, status = self.check_enable_feedback()
        self.validate_feedback_joint_limits(joints, margin=0.1)
        return raw, joints, status

    def accept_target(self, values):
        if len(values) != 6 or not all(math.isfinite(v) for v in values):
            self.reject_target(TargetStepExceeded('Expected six finite pose values'))
            return

        try:
            current_raw, joints, status = self.check_ready()
            if self.pause_for_negative_j2(joints, status):
                return
            current = [v / 1000.0 for v in current_raw]

            # Bound target increments and target-to-measurement lead independently.
            previous = ([v / 1000.0 for v in self.target]
                        if self.target is not None and time.monotonic() - self.last_target_time <= .3
                        else current)
            tracking_mm = (self.move_p_tracking_mm if self.use_move_p()
                           else self.get_parameter('max_tracking_mm').value)
            tracking_deg = (self.move_p_tracking_deg if self.use_move_p()
                            else self.get_parameter('max_tracking_deg').value)
            check_target_step(values, values, current, self.max_step_mm,
                              self.max_rotation_deg, tracking_mm, tracking_deg)
            if self.use_move_p() and self.joint_margin_guard_deg > 0:
                predicted = predict_joint_target(self.fk, joints, current, values)
                self.check_joint_margin_guard(joints, predicted)
            values = limit_pose_increment(values, previous, self.max_step_mm, self.max_rotation_deg)
            check_target_step(values, previous, current, self.max_step_mm + 1e-9,
                              self.max_rotation_deg + 1e-9, tracking_mm, tracking_deg)

            # Piper units: 0.001 mm / 0.001 degree
            self.target = [
                int(round(float(v) * 1000.0))
                for v in values
            ]

            self.last_target_time = time.monotonic()
            self.get_logger().debug(f'Accepted teleop target: {values}')
        except (TargetStepExceeded, TrackingLeadExceeded) as exc:
            self.reject_target(exc)
        except Exception as exc:
            self.latch_fault(exc, 'target receipt')

    def check_joint_margin_guard(self, joints, predicted):
        guard = self.joint_margin_guard_deg
        for i, (current, target, (lo, hi)) in enumerate(
                zip(joints, predicted, JOINT_LIMITS), 1):
            if not math.isfinite(target):
                raise TargetStepExceeded(f'Joint J{i} prediction is not finite')
            # Only block motion that moves closer to a limit; allow retreat.
            if target < lo + guard and target < current - 1e-6:
                raise TargetStepExceeded(
                    f'Joint J{i} predicted {target:.2f} deg approaches limit '
                    f'{lo:.1f} deg (guard {guard:.2f} deg)')
            if target > hi - guard and target > current + 1e-6:
                raise TargetStepExceeded(
                    f'Joint J{i} predicted {target:.2f} deg approaches limit '
                    f'{hi:.1f} deg (guard {guard:.2f} deg)')

    def reject_target(self, error, *, count_tracking_deviation=False):
        self.clear_target()
        if count_tracking_deviation:
            now = time.monotonic()
            self.tracking_rebases.append(now)
            if len(self.tracking_rebases) == 3 and now - self.tracking_rebases[0] <= 2:
                self.latch_fault(error, 'repeated tracking deviations')
                return
        self.reject_pub.publish(Bool(data=True))
        self.get_logger().warning(f'Teleop target rejected: {error}', throttle_duration_sec=1.0)

    def stop_callback(self, msg):
        if msg.data:
            self.teleop_blocked = True
            self.clear_target()
        elif self.teleop_state is TeleopState.READY and self.mode_is_fresh():
            self.teleop_blocked = False

    def teleop_callback(self, msg):
        if not self.teleop_blocked and self.teleop_state is TeleopState.READY and self.mode_is_fresh():
            self.accept_target(list(msg.data))

    def cancel_trajectory(self):
        self.trajectory_cancelled = True
        if self.trajectory_goal is not None:
            goal = self.trajectory_goal
            self.trajectory_goal = None
            try:
                goal.cancel_goal_async()
            except Exception as exc:
                self.get_logger().error(f'Trajectory cancellation request failed: {exc}')

    def send_trajectory(self, angles):
        from control_msgs.action import FollowJointTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.trajectory_joint_names
        point = JointTrajectoryPoint()
        point.positions = [math.radians(value / 1000) for value in angles]
        point.time_from_start.nanosec = 250_000_000
        goal.trajectory.points = [point]
        self.trajectory_cancelled = False
        self.trajectory_pending = self.trajectory.send_goal_async(goal)

        def accepted(future):
            try:
                handle = future.result()
                if not handle.accepted:
                    raise RuntimeError('Trajectory controller rejected the goal')
                self.trajectory_goal = handle
                result = handle.get_result_async()
                self.trajectory_pending = result
                result.add_done_callback(finished)
                if self.trajectory_cancelled:
                    self.cancel_trajectory()
            except Exception as exc:
                self.trajectory_pending = None
                if not self.trajectory_cancelled:
                    self.latch_fault(exc, 'trajectory acceptance')

        def finished(future):
            self.trajectory_goal = None
            self.trajectory_pending = None
            try:
                result = future.result()
                if not self.trajectory_cancelled and (result.status != 4 or result.result.error_code):
                    raise RuntimeError(f'Trajectory execution failed: {result.result.error_string}')
            except Exception as exc:
                if not self.trajectory_cancelled:
                    self.latch_fault(exc, 'trajectory result')

        self.trajectory_pending.add_done_callback(accepted)

    def send_move_p_command(self, pose_raw, status):
        """Delegate Cartesian IK and motion planning to the PiPER controller."""
        measured = np.array(pose_raw) / 1000
        goal = np.array(self.target) / 1000
        check_target_step(
            goal, goal, measured, self.max_step_mm, self.max_rotation_deg,
            self.move_p_tracking_mm + .001, self.move_p_tracking_deg + .0005)
        self.require_control_mode(status.arm_status)
        now = time.monotonic()
        target = tuple(self.target)
        if target != self.last_move_p_target:
            self.last_move_p_target = target
            self.move_p_target_since = now
        elif (now - self.move_p_target_since > self.move_p_settle_timeout
              and not self.move_p_target_reached(goal, measured)):
            raise RuntimeError(
                f'MOVE_P target did not settle within {self.move_p_settle_timeout:.3f} s: '
                f'goal={goal.tolist()}, measured={measured.tolist()}')
        if self.last_send_time is None:
            self.get_logger().info(
                f'First MOVE_P request: target_mdeg={self.target}, '
                f'measured_mm_deg={measured.tolist()}, speed={self.speed}')
        # Mirror the official MOVE_P ordering: mode first, then the three pose frames.
        # Repeated 0x151 every 20 ms was suspected of restarting the controller,
        # so move_p_mode_interval>0 only refreshes the mode command periodically.
        if (self.move_p_mode_interval <= 0
                or now - self.last_move_p_mode_time >= self.move_p_mode_interval):
            self.piper.MotionCtrl_2(1, MOVE_P, self.speed, 0, 0, self.installation_pos)
            self.last_move_p_mode_time = now
        self.piper.EndPoseCtrl(*self.target)
        self.get_logger().info(
            f'MOVE_P tracking: target_mdeg={self.target}, measured_mm_deg={measured.tolist()}',
            throttle_duration_sec=0.5)

    def move_p_target_reached(self, goal, measured):
        return (math.dist(goal[:3], measured[:3]) <= self.move_p_tracking_mm
                and max_angular_delta(goal, measured) <= self.move_p_tracking_deg)

    def record_send_window(self):
        now = time.monotonic()
        if self.last_send_time is not None:
            self.max_send_gap = max(self.max_send_gap, now - self.last_send_time)
        self.last_send_time = now
        self.send_window_count += 1
        elapsed = now - self.send_window_start
        if elapsed >= 2.0:
            if not self.use_move_p() and self.trajectory is None and len(self.joint_trace) >= 6:
                # Average over five intervals: feedback can repeat between ticks.
                start, q0, cmd0 = self.joint_trace[-6]
                end, q1, cmd1 = self.joint_trace[-1]
                if end > start:
                    commanded = (np.subtract(cmd1, cmd0) / (1000 * (end - start))).round(2)
                    measured = (np.subtract(q1, q0) / (end - start)).round(2)
                    self.get_logger().info(
                        f'Joint speed estimate ({end-start:.3f}s, deg/s): '
                        f'command={commanded.tolist()}, feedback={measured.tolist()}')
            self.get_logger().info(
                f'Cartesian stream: {self.send_window_count/elapsed:.1f} Hz, '
                f'max gap={self.max_send_gap*1000:.1f} ms, '
                f'target={[round(v/1000, 3) for v in self.target]}')
            self.send_window_start = now
            self.send_window_count = 0
            self.max_send_gap = 0.0

    def limit_joint_acceleration(self, command, joints, now):
        """Smooth per-tick joint command changes with an acceleration bound."""
        limit = self.max_joint_accel_deg_s2
        previous = self.last_joint_command
        if limit <= 0 or previous is None or self.last_joint_send_time is None:
            self.last_joint_velocity = [0.0] * 6
            self.last_joint_send_time = now
            return command
        dt = now - self.last_joint_send_time
        if not 1e-3 <= dt <= 0.2:
            self.last_joint_velocity = [0.0] * 6
            self.last_joint_send_time = now
            return command
        target_deg = [value / 1000.0 for value in command]
        previous_deg = [value / 1000.0 for value in previous]
        desired_velocity = [(t - p) / dt for t, p in zip(target_deg, previous_deg)]
        old_velocity = self.last_joint_velocity or [0.0] * 6
        delta = limit * dt
        velocity = [v + max(-delta, min(delta, d - v))
                    for v, d in zip(old_velocity, desired_velocity)]
        candidate = [p + v * dt for p, v in zip(previous_deg, velocity)]
        lead = max(abs(c - j) for c, j in zip(candidate, joints))
        if lead > 0.9 * self.max_joint_lead_deg:
            velocity = desired_velocity
            candidate = target_deg
        self.last_joint_velocity = velocity
        self.last_joint_send_time = now
        return [int(round(value * 1000.0)) for value in candidate]

    def plan_joint_command(self, target_command, joints, window, now):
        planner = self.joint_planner
        if self.last_planner_time is not None:
            gap = now - self.last_planner_time
            if not 1e-3 <= gap <= 0.2:
                planner.reset()
        safe_lower, safe_upper = safe_joint_window(
            joints, window, self.max_joint_lead_deg)
        state = planner.step(
            [value / 1000.0 for value in target_command],
            joints, safe_lower, safe_upper)
        self.last_planner_time = now
        return [int(round(value * 1000.0)) for value in state.position]

    def send_command(self):
        if self.teleop_state is TeleopState.HOMING:
            try:
                if not self.mode_is_fresh():
                    self.leave_teleop()
                    return
                self.homing_tick()
            except Exception as exc:
                self.latch_fault(exc, 'zero homing')
            return
        if self.target is None:
            self.last_joint_command = None
            self.last_joint_velocity = None
            self.last_joint_send_time = None
            self.last_move_p_target = None
            self.move_p_target_since = None
            self.last_move_j_refresh = float("-inf")
            self.last_move_p_mode_time = float("-inf")
            self.last_send_time = None
            self.send_window_start = time.monotonic()
            self.send_window_count = 0
            self.max_send_gap = 0.0
            self.reset_joint_planner()
            if (self.use_mit() and self.teleop_state is TeleopState.READY
                    and getattr(self, 'mit_hold_command', None) is not None):
                try:
                    if not self.mode_is_fresh():
                        self.leave_teleop()
                        return
                    _, joints, status = self.check_ready()
                    if self.pause_for_negative_j2(joints, status):
                        return
                    self.require_control_mode(status.arm_status)
                    self.check_mit_hold_drift(joints, self.mit_hold_command, ramp=1.0)
                    self.send_mit_hold(
                        self.mit_hold_command, joints=joints, now=time.monotonic(),
                        ramp=1.0, idle=True)
                except Exception as exc:
                    self.latch_fault(exc, 'mit hold')
            return
        if time.monotonic() - self.last_target_time > self.get_parameter('command_timeout').value:
            self.clear_target()
            return
        if not self.mode_is_fresh():
            self.leave_teleop()
            return
        if self.teleop_state is not TeleopState.READY or self.teleop_blocked:
            self.clear_target()
            return
        if self.trajectory_pending is not None:
            return

        try:
            raw, joints, status = self.check_ready()
            if self.pause_for_negative_j2(joints, status):
                return
            if self.use_move_p():
                self.send_move_p_command(raw, status)
                self.record_send_window()
                return

            measured = np.array(raw) / 1000
            goal = np.array(self.target) / 1000
            check_target_step(goal, goal, measured, self.max_step_mm,
                              self.max_rotation_deg, self.get_parameter('max_tracking_mm').value + .001,
                              self.get_parameter('max_tracking_deg').value + .0005)
            window = joint_command_window(joints, self.teleop_limits)
            now = time.monotonic()
            if isinstance(self.joint_planner, RuckigPositionJointPlanner):
                if (self.last_planner_time is not None
                        and not 1e-3 <= now - self.last_planner_time <= 0.2):
                    self.joint_planner.reset()
                ref_joints = (list(self.joint_planner.position)
                              if self.joint_planner.position is not None else joints)
                joint_command = reference_joint_target(
                    self.fk, ref_joints, joints, measured, goal, self.teleop_limits,
                    fk_mismatch_mm=self.fk_mismatch_mm,
                    fk_mismatch_deg=self.fk_mismatch_deg, window=window)
            else:
                joint_command = teleop_joint_step(
                    self.fk, joints, measured, goal, self.teleop_limits, self.last_joint_command,
                    max_step_deg=self.max_joint_step_deg, max_lead_deg=self.max_joint_lead_deg,
                    fk_mismatch_mm=self.fk_mismatch_mm, fk_mismatch_deg=self.fk_mismatch_deg,
                    window=window)
            if self.last_send_time is None:
                self.get_logger().info(
                    f'First teleop joint request: measured_deg={joints}, '
                    f'command_mdeg={joint_command}, pose={measured.tolist()}, '
                    f'goal={goal.tolist()}')

            if self.trajectory is not None:
                self.send_trajectory(joint_command)
                self.last_joint_command = joint_command
            else:
                if self.joint_planner is not None:
                    command = self.plan_joint_command(joint_command, joints, window, now)
                    # Inherited velocity or a timing reset can move the output
                    # beyond the step bound already applied to the IK input.
                    previous = self.last_joint_command
                    if previous is None:
                        previous = [round(angle * 1000) for angle in joints]
                    step = max(abs(q - p) for q, p in zip(command, previous)) / 1000
                    if step > self.max_joint_step_deg:
                        raise TrackingLeadExceeded(
                            f'Planned joint step {step:.3f} deg exceeds '
                            f'{self.max_joint_step_deg:.3f} deg')
                else:
                    # Use the latest bounded IK step each tick, without a queued segment.
                    command = self.limit_joint_acceleration(joint_command, joints, now)
                lead = max(abs(value / 1000 - angle) for value, angle in zip(command, joints))
                if lead > self.max_joint_lead_deg:
                    raise TrackingLeadExceeded(
                        f'Joint trajectory lead {lead:.3f} deg exceeds '
                        f'{self.max_joint_lead_deg:.3f} deg')
                # Only refresh the mode that the controller already reports.
                arm_status = status.arm_status
                expected_mode = MOVE_MIT if self.use_mit() else MOVE_J
                if (int(arm_status.ctrl_mode) != 1
                        or int(arm_status.mode_feed) != expected_mode
                        or int(arm_status.teach_status) != 0):
                    mode_name = 'MIT' if self.use_mit() else 'MOVE_J'
                    raise RuntimeError(f'PiPER left CAN {mode_name} during teleoperation')
                angles = [value / 1000 for value in command]
                if clearance_overtook_plan(angles, self.last_joint_command, joints, window,
                                           self.teleop_limits, self.joint_planner):
                    raise TrackingLeadExceeded(
                        'Feedback overtook Ruckig near joint limit; discarding stale target')
                validate_joint_angles(angles, window)
                if self.use_mit():
                    self.mit_idle_since = None
                    if self.last_send_time is None and self.mit_hold_command is not None:
                        self.bumpless_mit_handoff(self.mit_hold_command, command)
                    # Keep v_des=0 (pure viscous damping -kd*v): 12-bit v_des over [-45, 45] rad/s
                    # has a coarse 1.26 deg/s quantization step that causes torque knocks at startup.
                    p_des_mdeg, torques = self.compute_mit_command(angles, joints, now, ramp=1.0)
                    self.piper.MitCtrl(p_des_mdeg, [0.0] * 6, self.mit_kp, self.mit_kd, torques)
                    self.mit_hold_command = list(command)
                else:
                    self.piper.JointCtrl(*command)
                self.last_joint_command = command
                if not self.use_mit() and now - self.last_move_j_refresh >= .1:
                    self.piper.MotionCtrl_2(1, MOVE_J, self.speed, 0, 0, self.installation_pos)
                    self.last_move_j_refresh = now
                if self.last_send_time is None:
                    self.joint_trace.clear()
                self.joint_trace.append((round(now, 3), tuple(joints), tuple(command)))
                self.get_logger().info(
                    f'Joint tracking: request_mdeg={command}, measured_deg={joints}',
                    throttle_duration_sec=0.5)
            self.record_send_window()

        except TrackingLeadExceeded as exc:
            self.reject_target(exc, count_tracking_deviation=True)
        except Exception as exc:
            self.latch_fault(exc, f'command send, recent joint sends={list(self.joint_trace)}')

    def publish_state(self):
        try:
            self.check_feedback_family()
            raw = self.get_pose_raw()
            joints = self.get_joint_angles()
            self.had_standard_feedback = True
            self.feedback_fault_kinds.clear()

            stamp = self.get_clock().now().to_msg()

            # Euler feedback: mm and degree
            euler = [v / 1000.0 for v in raw]
            self.euler_pub.publish(Float64MultiArray(data=euler))

            # PoseStamped: metre and quaternion
            pose = PoseStamped()
            pose.header.stamp = stamp
            pose.header.frame_id = self.target_frame
            pose.pose.position.x = raw[0] / 1000000.0
            pose.pose.position.y = raw[1] / 1000000.0
            pose.pose.position.z = raw[2] / 1000000.0
            q = rpy_to_quaternion(*(math.radians(v) for v in euler[3:]))
            pose.pose.orientation.x = q[0]
            pose.pose.orientation.y = q[1]
            pose.pose.orientation.z = q[2]
            pose.pose.orientation.w = q[3]
            self.pose_pub.publish(pose)

            # JointState: radian
            js = JointState()
            js.header.stamp = stamp
            js.name = [f'joint{i}' for i in range(1, 7)]
            js.position = [math.radians(v) for v in joints]
            self.joint_pub.publish(js)
            self.status_pub.publish(String(data=str(self.piper.GetArmStatus())))

        except Exception as e:
            if (isinstance(e, FeedbackUnavailable)
                    and self.teleop_state in (TeleopState.READY, TeleopState.HOMING,
                                              TeleopState.J2_PAUSED)):
                self.latch_fault(e, 'state feedback')
            if isinstance(e, FeedbackUnavailable) and (
                    self.had_standard_feedback or 'Alternate PiPER feedback' in str(e)):
                self.save_feedback_fault(e)
            self.get_logger().warning(
                f"Feedback error: {e}", throttle_duration_sec=2.0
            )

    def destroy_node(self):
        if self.limit_readback is not None:
            self.limit_readback.close()
        self.feedback_health.close()
        try:
            self.piper.DisconnectPort()
            self.get_logger().info("Piper CAN disconnected")
        except Exception as e:
            self.get_logger().error(str(e))

        super().destroy_node()


def main(args=None):
    # Own the arm before constructing the SDK or opening CAN.
    try:
        lock = acquire_interface_lock()
    except BlockingIOError:
        raise SystemExit('Another Piper interface already owns the arm; not opening CAN')
    rclpy.init(args=args)

    node = None

    try:
        node = PiperEndPoseNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()
        lock.close()


if __name__ == "__main__":
    main()
