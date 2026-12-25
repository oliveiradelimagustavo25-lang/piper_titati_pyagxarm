"""PiPER S-V1.9-1 transport for the existing mdeg / micrometre control loop."""
from copy import copy
import math
from threading import Lock
import time
from types import SimpleNamespace as NS

from can import BusState
import pyAgxArm
from pyAgxArm import AgxArmFactory, ArmModel, PiperFW, create_agx_arm_config
from pyAgxArm.protocols.can_protocol.msgs.piper.default import ArmMsgReqFirmware


# A uses the intersection of JOINT_LIMITS and these piper_sdk 0.7.0a1
# C_PiperParamManager defaults, notably the narrower J6 window.
BASELINE_LIMITS_RAD = (
    (-2.6179, 2.6179), (0., 3.14), (-2.967, 0.),
    (-1.745, 1.745), (-1.22, 1.22), (-2.09439, 2.09439),
)
DRIVERS = range(0x261, 0x267)
HIGH_SPD = range(0x251, 0x257)
POSE = range(0x2A2, 0x2A5)
JOINTS = range(0x2A5, 0x2A8)
FEEDBACK = frozenset((0x2A1, *DRIVERS, *POSE, *JOINTS))


class FeedbackUnavailable(RuntimeError):
    """Missing or stale communication, distinct from a reported hardware fault."""


def trace_can_sender(send, records, success):
    """Capture SDK sends and stop the stream when a motion frame fails."""
    def traced(can_id, data, *args, **kwargs):
        started = time.monotonic_ns()
        payload = bytes(data).hex()
        try:
            result = send(can_id, data, *args, **kwargs)
        except Exception as exc:
            records.append((started, f'{can_id:#x}', payload, type(exc).__name__))
            raise
        records.append((started, f'{can_id:#x}', payload, str(result)))
        if 0x151 <= can_id <= 0x15F and result != success:
            raise RuntimeError(f'CAN motion send failed at {can_id:#x}: {result}')
        return result

    return traced


class ArmStatus(NS):
    def __str__(self):
        s = self.arm_status
        errors = ''.join(
            f' Joint {i} Angle Limit Status: {getattr(s.err_status, f"joint_{i}_angle_limit")}\n'
            for i in range(1, 7))
        errors += ''.join(
            f' Joint {i} Communication Status: {getattr(s.err_status, f"communication_status_joint_{i}")}\n'
            for i in range(1, 7))
        return (f'time stamp:{self.time_stamp}\nHz:{self.Hz}\n'
                f'Control Mode: {s.ctrl_mode}\nArm Status: {s.arm_status}\n'
                f'Mode Feed: {s.mode_feed}\nTeach Status: {s.teach_status}\n'
                f'Motion Status: {s.motion_status}\nTrajectory Num: {s.trajectory_num}\n'
                f'Error Code: {s.err_code}\nError Status: \n{errors}\n')


class AgxAdapter:
    """Keep A's call sites and scheduling. Construction never opens a bus."""

    def __init__(self, can_name, records):
        if pyAgxArm.__version__ != '1.0.0':
            raise RuntimeError('PiPER adapter requires pyAgxArm 1.0.0')
        config = create_agx_arm_config(
            robot=ArmModel.PIPER, firmeware_version=PiperFW.V189,
            channel=can_name, interface='socketcan', bitrate=1_000_000,
            auto_connect=False, enable_check_can=False, timeout=.05,
            joint_limits={f'joint{i}': pair for i, pair in enumerate(BASELINE_LIMITS_RAD, 1)})
        self.arm = AgxArmFactory.create_arm(config)
        self.arm.set_auto_set_motion_mode_enabled(False)
        self.arm.set_joint_limits_enabled(True)
        # A retries every tick before mode confirmation, then schedules refreshes.
        self.arm.get_context().set_tx_repeat_min_interval(0x151, 0.)
        self._lock = Lock()
        self._stamps = {}
        self._expected = ()
        comm = self.arm.create_comm()
        self._parse = comm.get_callback()
        comm.set_callback(self._receive)
        # CanCommImpl.send swallows ENETDOWN/ENOBUFS and recv can clear
        # last_error concurrently. Use this instance's python-can sender directly.
        def send(can_id, data, frame):
            bus = comm.send_bus
            if bus is None or bus.state != BusState.ACTIVE:
                raise RuntimeError(f'CAN bus not active at {can_id:#x}')
            return bus.send(frame)

        self._traced_send = trace_can_sender(send, records, None)
        comm.send = self._send_frame

    def ConnectPort(self):
        try:
            self.arm.connect()
            # Match A's PiperInit. These replies never certify entry limits.
            self.SearchAllMotorMaxAngleSpd()
            self.SearchAllMotorMaxAccLimit()
            self._transmit((0x4AF,), self.arm._send_msg, ArmMsgReqFirmware())
        except Exception:
            self.DisconnectPort()
            raise

    def DisconnectPort(self):
        self.arm.disconnect()

    def _transmit(self, ids, method, *args):
        # The SDK silently returns for a missing encoder or throttled frame.
        self._expected = ids
        try:
            method(*args)
            if self._expected:
                raise RuntimeError(f'Missing pyAgxArm TX frame {self._expected[0]:#x}')
        finally:
            self._expected = ()

    def _send_frame(self, frame):
        can_id = frame.arbitration_id
        if not self._expected or self._expected[0] != can_id:
            raise RuntimeError(f'Unexpected pyAgxArm TX frame {can_id:#x}')
        if can_id == 0x4AF and frame.data == b'\x01':
            # SDK emits DLC 1. V3 used an eight-byte query.
            frame.data.extend(bytes(7))
            frame.dlc = 8
        if frame.is_extended_id or frame.dlc != 8 or len(frame.data) != 8:
            raise RuntimeError(f'Invalid PiPER TX frame {can_id:#x}')
        result = self._traced_send(can_id, frame.data, frame)
        if result is not None:
            raise RuntimeError(f'CAN send failed at {can_id:#x}: {result}')
        self._expected = self._expected[1:]

    def _query(self, content):
        for i in range(1, 7):
            request = self.arm._MSG_SearchMotorMaxAngleSpdAccLimit(
                joint_index=i, search_content=content)
            self._transmit((0x472,), self.arm._send_msg, request)

    def SearchAllMotorMaxAngleSpd(self):
        self._query(1)

    def SearchAllMotorMaxAccLimit(self):
        self._query(2)

    def EnableArm(self, motor, flag):
        if (motor, flag) != (7, 2):
            raise ValueError('Expected all-axis enable')
        # SDK translates 255 to wire index 7. Ignore its cached return value.
        self._transmit((0x471,), self.arm.enable, 255)

    def MotionCtrl_2(self, ctrl, mode, speed, mit, residence, installation):
        valid_pos_vel = ctrl == 1 and mode in (0, 1) and not mit and not residence
        valid_mit = ctrl == 1 and mode == 6 and mit == 0xAD and not residence
        if not (valid_pos_vel or valid_mit):
            raise ValueError('Expected CAN MOVE_P, MOVE_J, or MOVE_MIT')
        # Both set_speed_percent and set_installation_pos would send extra 0x151s.
        msg = self.arm._MSG_ModeCtrl(ctrl, mode, speed, mit, residence, installation)
        self._transmit((0x151,), self.arm._send_msg, msg)

    def JointCtrl(self, *values):
        angles = [math.radians(v / 1000.) for v in values]
        if len(angles) != 6 or any(not lo <= a <= hi for a, (lo, hi)
                                   in zip(angles, BASELINE_LIMITS_RAD)):
            raise ValueError('Joint target outside baseline limits')
        self._transmit((0x155, 0x156, 0x157), self.arm.move_j, angles)

    def MitCtrl(self, positions_mdeg, velocities_deg_s, kps, kds, torques_nm):
        if any(len(vec) != 6 for vec in (
                positions_mdeg, velocities_deg_s, kps, kds, torques_nm)):
            raise ValueError('Expected six values for each MIT control vector')
        angles = [math.radians(v / 1000.) for v in positions_mdeg]
        if any(not math.isfinite(a) or not lo <= a <= hi
               for a, (lo, hi) in zip(angles, BASELINE_LIMITS_RAD)):
            raise ValueError('MIT joint target outside baseline limits')
        for j, (angle, vel_deg_s, kp, kd, t_ff) in enumerate(
                zip(angles, velocities_deg_s, kps, kds, torques_nm), 1):
            v_rad_s = math.radians(float(vel_deg_s))
            kp_f, kd_f, t_f = float(kp), float(kd), float(t_ff)
            if (not all(math.isfinite(x) for x in (v_rad_s, kp_f, kd_f, t_f))
                    or not 0.0 <= kp_f <= 500.0 or not 0.0 <= kd_f <= 5.0
                    or abs(v_rad_s) > 45.0):
                raise ValueError(f'MIT parameters out of range on J{j}')
            self._transmit(
                (0x15A + j - 1,), self.arm.move_mit,
                j, angle, v_rad_s, kp_f, kd_f, t_f)

    def EndPoseCtrl(self, *values):
        if len(values) != 6 or any(abs(v) > limit for v, limit in
                                   zip(values[3:], (180000, 90000, 180000))):
            raise ValueError('Flange target would be clamped by pyAgxArm')
        pose = [v / 1e6 for v in values[:3]] + [math.radians(v / 1000.) for v in values[3:]]
        self._transmit((0x152, 0x153, 0x154), self.arm.move_p, pose)

    def _receive(self, frame):
        # The SDK updates cached objects in place, even for partial groups.
        can_id = frame.arbitration_id
        if ((can_id not in FEEDBACK and can_id not in HIGH_SPD)
                or frame.is_extended_id or frame.is_error_frame
                or frame.is_remote_frame or frame.is_fd
                or frame.dlc != 8 or len(frame.data) != 8):
            return
        with self._lock:
            self._parse(frame)
            self._stamps[can_id] = frame.timestamp

    def _stamp(self, ids, timeout=.5):
        # python-can SocketCAN timestamps are wall-clock seconds. A separate
        # passive process still checks receipt of every ID using monotonic time.
        now = time.time()
        for can_id in ids:
            if not 0 <= now - self._stamps.get(can_id, 0.) <= timeout:
                raise FeedbackUnavailable(f'Missing/stale pyAgxArm frame {can_id:#x}')
        return min(self._stamps[i] for i in ids)

    def GetArmStatus(self):
        with self._lock:
            stamp = self._stamp((0x2A1,))
            status = self.arm.get_arm_status()
            s = status.msg
            return ArmStatus(time_stamp=stamp, Hz=status.hz, arm_status=NS(
                ctrl_mode=s.ctrl_mode, arm_status=s.arm_status, mode_feed=s.mode_feedback,
                teach_status=s.teach_status, motion_status=s.motion_status,
                trajectory_num=s.trajectory_num, err_code=s.err_code, err_status=copy(s.err_status)))

    def GetArmHighSpdInfoMsgs(self):
        with self._lock:
            stamp = self._stamp(HIGH_SPD, 1.)
            result = NS(time_stamp=stamp)
            for i, can_id in enumerate(HIGH_SPD, 1):
                state = self.arm.get_motor_states(i)
                if state is None:
                    raise FeedbackUnavailable(f'Missing high-speed motor {i} feedback')
                m = state.msg
                setattr(result, f'motor_{i}', NS(
                    can_id=can_id, position=m.position, velocity=m.velocity,
                    current=m.current, torque=m.torque))
            return result

    def GetArmLowSpdInfoMsgs(self):
        with self._lock:
            result = NS(time_stamp=self._stamp(DRIVERS, 1.))
            for i, can_id in enumerate(DRIVERS, 1):
                driver = self.arm.get_driver_states(i)
                if driver is None or driver.timestamp != self._stamps[can_id]:
                    raise FeedbackUnavailable(f'Missing driver {i} feedback')
                setattr(result, f'motor_{i}', NS(
                    can_id=can_id, foc_status=copy(driver.msg.foc_status)))
            return result

    def GetArmEnableStatus(self):
        with self._lock:
            self._stamp(DRIVERS, 1.)
            return self.arm.get_joints_enable_status_list()

    def GetArmJointMsgs(self):
        with self._lock:
            stamp = self._stamp(JOINTS)
            angles = self.arm.get_joint_angles()
            if angles is None:
                raise FeedbackUnavailable('Invalid SDK joint feedback')
            joints = {f'joint_{i}': round(math.degrees(v) * 1000)
                      for i, v in enumerate(angles.msg, 1)}
            return NS(time_stamp=stamp, joint_state=NS(**joints))

    def GetArmEndPoseMsgs(self):
        with self._lock:
            stamp = self._stamp(POSE)
            pose = self.arm.get_flange_pose()
            if pose is None:
                raise FeedbackUnavailable('Invalid SDK flange feedback')
            xyz = [round(v * 1e6) for v in pose.msg[:3]]
            rpy = [round(math.degrees(v) * 1000) for v in pose.msg[3:]]
            return NS(time_stamp=stamp, end_pose=NS(
                X_axis=xyz[0], Y_axis=xyz[1], Z_axis=xyz[2],
                RX_axis=rpy[0], RY_axis=rpy[1], RZ_axis=rpy[2]))
