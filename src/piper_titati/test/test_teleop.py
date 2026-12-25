"""Offline callbacks only: no ROS nodes or CAN connections are created."""
from collections import deque
from types import SimpleNamespace as NS
import time
import unittest

from piper_titati import piper_joy_pose_node as arm
from piper_titati import piper_end_pose_node as receiver


def fake_receiver(**overrides):
    node = object.__new__(receiver.PiperEndPoseNode)
    node.__dict__.update(
        teleop_state=receiver.TeleopState.WAITING, mode_active=True, mode_armed=True,
        mode_joy_time=time.monotonic(), mode_sticks_neutral=True, teleop_blocked=True,
        target=None, last_joint_command=None, trajectory=None, trajectory_pending=None,
        verify_entry_limits=lambda: None,
        check_enable_feedback=lambda: ([0.] * 6, [0.] * 6, NS(
            arm_status=NS(ctrl_mode=1, mode_feed=1, teach_status=0))),
        prepare_control_mode=lambda enabled, status=None: True, auto_enable_on_mode=False,
        control_backend='move_j', move_j_planner='direct', joint_planner=None,
        last_planner_time=None, use_move_p=lambda: False, move_p_mode_interval=0.0,
        last_move_p_mode_time=float('-inf'), max_joint_accel_deg_s2=0.0,
        last_joint_velocity=None, last_joint_send_time=None,
        enable_started=time.monotonic(), last_enable_attempt=float('-inf'),
        homing_started=None, homing_settled_since=None,
        move_j_homing_tolerance_deg=.2, move_j_homing_settle_time=.5,
        move_j_homing_timeout=15.0, speed=20, installation_pos=1,
        last_move_j_refresh=float('-inf'), joint_limit_tolerance_deg=.5,
        teleop_limits=receiver.JOINT_LIMITS, last_target_time=0.0,
        max_step_mm=.5, max_rotation_deg=.5,
        get_parameter=lambda name: NS(value=getattr(node, name)),
        feedback_wait_started=None, command_timeout=.3, enable_timeout=5.0,
        max_tracking_mm=2.0, max_tracking_deg=2.0,
        limit_readback=None, limits_verified=False, last_send_time=None,
        tracking_rebases=deque(maxlen=3), joint_trace=deque(maxlen=16),
        ready_pub=NS(publish=lambda _: None), reject_pub=NS(publish=lambda _: None),
        check_ready=lambda: ([0.] * 6, [0.] * 6,
                             NS(arm_status=NS(ctrl_mode=1, mode_feed=1, teach_status=0))),
        get_logger=lambda: NS(info=lambda _: None, error=lambda _: None,
                              warning=lambda *args, **kwargs: None),
    )
    node.__dict__.update(overrides)
    return node


class TeleopTests(unittest.TestCase):
    def setUp(self):
        self.out, self.stops = [], []
        self.axes = [0.] * 8
        self.axes[7] = -1.
        config = dict(enabled=True, mode_axis=7, mode_value=-1., height_axis=5,
                      height_value=0., idle_axis=4, axes=[2, 0, 1, 3],
                      signs=[-1., 1., -1., 1.], speeds=[2.] * 4, deadzone=.05,
                      timeout=.3, limit_relative_xyz=True, travel=[50., 50., 50., 15.], accelerations=[10.] * 4,
                      release_accelerations=[1.] * 4, jerks=[0.] * 4,
                      release_jerks=[0.] * 4, tracking_lead=arm.TRACKING_LEAD,
                      lower=[0.] * 4, upper=[0.] * 4)
        self.node = NS(config=config, max_axis=7, active=False, target=None,
                       ready=True, ready_time=time.monotonic(),
                       neutral_required=True, stop_sent=False, limits_anchored=False,
                       joy_time=0., pose_time=time.monotonic(),
                       tick_time=time.monotonic(),
                       current=[100., 0., 200., 0., 90., 0.],
                       velocity=[0.] * 4, smoothed_velocity=[0.] * 4, reference_pose=None, relative_limits=True,
                       publisher=NS(publish=self.out.append),
                       stop_publisher=NS(publish=self.stops.append))
        self.node.stop = lambda: arm.PiperJoyPoseNode.stop(self.node)
        self.node.reset_motion = lambda: arm.PiperJoyPoseNode.reset_motion(self.node)
        self.node.signal_stop = lambda: arm.PiperJoyPoseNode.signal_stop(self.node)

    def joy(self):
        arm.PiperJoyPoseNode.on_joy(self.node, NS(axes=list(self.axes)))

    def tick(self):
        self.node.tick_time = time.monotonic() - .05
        arm.PiperJoyPoseNode.tick(self.node)

    def test_relative_xyz_off_crosses_old_window_but_clamps_yaw(self):
        self.node.config.update(limit_relative_xyz=False, travel=[100., 100., 100., 30.])
        self.node.current = [56.127, 0., 213.266, 0., 85., 0.]
        self.joy(); self.tick()
        self.node.current = [156.127, -100., 313.266, 0., 85., 30.]
        self.axes[:4] = [-1., -1., -1., 1.]
        self.joy(); self.tick()
        goal = self.out[-1].data
        self.assertGreater(goal[0], 156.127)
        self.assertLess(goal[1], -100.)
        self.assertGreater(goal[2], 313.266)
        self.assertEqual(goal[5], 30.)
        self.assertEqual(self.node.config['lower'][3], -30.)

    def test_entry_requires_neutral_then_moves_x(self):
        self.axes[2] = 1.
        self.joy(); self.tick()
        self.assertFalse(self.out)
        self.axes[2] = 0.
        self.joy(); self.tick()
        self.axes[2] = 1.
        self.joy(); self.tick()
        self.assertLess(self.out[-1].data[0], 100.)

    def test_neutral_sends_no_target_and_release_cancels(self):
        self.joy(); self.tick()
        self.assertFalse(self.out)
        self.assertTrue(self.stops[-1].data)
        self.axes[2] = 1.; self.joy(); self.tick()
        self.assertEqual(len(self.out), 1)
        lower = list(self.node.config['lower'])
        self.axes[2] = 0.; self.joy()
        for _ in range(100):
            if self.node.target is None:
                break
            self.tick()
        self.assertIsNone(self.node.target)
        self.assertTrue(self.stops[-1].data)
        before = len(self.out)
        self.axes[2] = 1.; self.joy(); self.tick()
        self.assertEqual(len(self.out), before + 1)
        self.assertEqual(self.node.config['lower'], lower)

    def test_release_decelerates_before_stop(self):
        self.joy(); self.tick()  # neutral
        self.axes[2] = 1.; self.joy()
        for _ in range(5):
            self.tick()
        self.assertTrue(self.out)
        self.assertEqual(sum(not msg.data for msg in self.stops), len(self.out))
        self.assertFalse(self.stops[-1].data)
        self.axes[2] = 0.; self.joy()
        count = len(self.out)
        self.tick()
        self.assertEqual(len(self.out), count + 1)  # still moving while decelerating
        self.assertFalse(self.stops[-1].data)
        for _ in range(100):
            if self.node.target is None:
                break
            self.tick()
        self.assertIsNone(self.node.target)
        self.assertTrue(self.stops[-1].data)

    def test_exit_idle_invalid_and_timeout_stop(self):
        for trigger in ('exit', 'idle', 'invalid', 'timeout'):
            with self.subTest(trigger=trigger):
                self.setUp(); self.joy(); self.tick()
                if trigger == 'exit':
                    self.axes[5] = -1.; self.joy()
                elif trigger == 'idle':
                    self.axes[4] = 1.; self.joy()
                elif trigger == 'invalid':
                    self.axes[0] = float('nan'); self.joy()
                else:
                    self.node.joy_time -= 1.; self.tick()
                self.assertTrue(self.stops[-1].data)
                self.assertIsNone(self.node.target)
                count = len(self.out)
                self.tick()
                self.assertEqual(len(self.out), count)

    def test_piper_joint_step_tracks_four_cartesian_axes(self):
        import math
        fk = receiver.C_PiperForwardKinematics(1)
        joints = [0, 26.969, -1.087, 1.712, 23.313, 3.075]
        pose = fk.CalFK(list(map(math.radians, joints)))[-1]
        for axis in (0, 1, 2, 5):
            goal = list(pose)
            goal[axis] += .1
            raw = receiver.teleop_joint_step(fk, joints, pose, goal, receiver.JOINT_LIMITS)
            self.assertLessEqual(max(abs(v/1000-q) for v,q in zip(raw,joints)), .201)
            moved = fk.CalFK([math.radians(v/1000) for v in raw])[-1]
            self.assertLess(math.dist(receiver.pose_delta(goal, moved), [0]*6), .1)
        mismatch = list(pose)
        mismatch[2] += 10
        with self.assertRaisesRegex(RuntimeError, 'FK disagrees'):
            receiver.teleop_joint_step(fk, joints, mismatch, pose, receiver.JOINT_LIMITS)

    def test_target_accumulates_with_anti_windup_and_fixed_rx_ry(self):
        current = [100., 0., 200., 10., 20., 30.]
        target = list(current)
        bounds = ([0., -50., 100., 0.], [200., 50., 300., 60.])
        target = arm.integrate(target, current, [2., 0., 0., 2.], .02, *bounds)
        self.assertAlmostEqual(target[0], 100.04)
        target = arm.integrate(target, current, [2., 0., 0., 2.], .02, *bounds)
        self.assertAlmostEqual(target[0], 100.08)
        self.assertAlmostEqual(target[5], 30.08)
        for _ in range(100):
            target = arm.integrate(target, current, [2., 2., 2., 2.], .02, *bounds)
        self.assertLessEqual(sum((target[i]-current[i])**2 for i in range(3)), 2.0**2 + 1e-10)
        self.assertLessEqual(target[5], 32.0)
        self.assertEqual(target[3:5], [10., 20.])

    def test_stale_target_is_bounded_and_ramp_limits_acceleration(self):
        current = [100., 0., 200., 10., 20., 30.]
        old = [103., 0., 200., 10., 20., 30.]
        result = arm.integrate(old, current, [2., 0., 0., 0.], .05,
                               [0., -50., 100., 0.], [200., 50., 300., 60.])
        self.assertEqual(result, old)
        self.assertEqual(arm.ramp([0.] * 4, [2.] * 4, .02, [10.] * 4), [.2] * 4)

    def test_teleop_increment_clamps_and_takes_short_angular_path(self):
        previous = [0., 0., 0., 0., 0., 179.9]
        goal = [.539, 0., 0., 0., 0., -179.9]
        next_pose = receiver.limit_pose_increment(goal, previous, .5, .5)
        self.assertAlmostEqual(next_pose[0], .5)
        self.assertGreater(next_pose[5], 179.9)
        self.assertLess(next_pose[5], 180.1)

    def test_stream_step_and_tracking_limits_are_separate(self):
        current = [0.] * 6
        previous = [1., 0., 0., 0., 0., 0.]
        target = [1.2, 0., 0., 0., 0., 0.]
        receiver.check_target_step(target, previous, current, .5, .5, 2., 2.)
        with self.assertRaisesRegex(RuntimeError, 'increment'):
            receiver.check_target_step(target, current, current, .5, .5, 2., 2.)
        with self.assertRaisesRegex(RuntimeError, 'Tracking'):
            receiver.check_target_step([2.1,0.,0.,0.,0.,0.], [1.9,0.,0.,0.,0.,0.],
                                       current, .5, .5, 2., 2.)

    def test_rejected_target_rebases_without_expanding_workspace(self):
        self.joy(); self.tick()
        before = list(self.node.config['lower'])
        self.node.target = [1.] * 6
        arm.PiperJoyPoseNode.on_rejected(self.node, NS(data=True))
        self.assertIsNone(self.node.target)
        self.assertEqual(self.node.config['lower'], before)
        self.assertTrue(self.node.limits_anchored)

    def test_stop_blocks_queued_teleop(self):
        accepted = []
        node = fake_receiver(target=[1.] * 6, teleop_blocked=False,
                             teleop_state=receiver.TeleopState.READY, accept_target=accepted.append)
        node.stop_callback(NS(data=True))
        node.teleop_callback(NS(data=[0.] * 6))
        self.assertIsNone(node.target)
        self.assertFalse(accepted)
        node.stop_callback(NS(data=False))
        node.teleop_callback(NS(data=[0.] * 6))
        self.assertEqual(accepted, [[0.] * 6])

    def test_move_j_entry_accepts_negative_j2_and_enables_without_seed(self):
        enables = []
        states = []
        joints = [0., -.4, -1., 0., 30., 0.]
        status = NS(time_stamp=time.time(),
                    arm_status=NS(ctrl_mode=0, mode_feed=receiver.MOVE_P,
                                  teach_status=0))
        node = fake_receiver(
            homing_started=None, auto_enable_on_mode=True,
            validate_feedback_joint_limits=lambda *args, **kwargs:
                self.fail('MOVE_J entry must not reject initial joint feedback'),
            check_enable_feedback=lambda: ([0.] * 6, joints, status),
            piper=NS(GetArmEnableStatus=lambda: [False] * 6,
                     EnableArm=lambda *args: enables.append(args),
                     JointCtrl=lambda *args: self.fail('no hold seed before enable'),
                     MotionCtrl_2=lambda *args: self.fail('no mode seed before enable')),
            ready_pub=NS(publish=states.append))
        receiver.PiperEndPoseNode.enable_tick(node)
        self.assertEqual(enables, [(7, 2)])
        self.assertIs(node.teleop_state, receiver.TeleopState.WAITING)
        self.assertFalse(states[-1].data)

    def test_check_enable_feedback_does_not_reject_initial_negative_j2(self):
        now = time.time()
        drivers = NS(time_stamp=now, **{
            f'motor_{i}': NS(can_id=0x260 + i, foc_status=NS(
                driver_overcurrent=0, driver_overheating=0, collision_status=0,
                driver_error_status=0, stall_status=0))
            for i in range(1, 7)})
        node = NS(
            check_feedback_family=lambda: None, limits_verified=True,
            get_pose_raw=lambda: [0] * 6,
            get_joint_angles=lambda: [0., -.4, -1., 0., 0., 0.],
            require_feedback=lambda *args, **kwargs: None,
            piper=NS(
                GetArmStatus=lambda: NS(
                    time_stamp=now,
                    arm_status=NS(arm_status=0, err_code=0)),
                GetArmLowSpdInfoMsgs=lambda: drivers))
        _, joints, _ = receiver.PiperEndPoseNode.check_enable_feedback(node)
        self.assertEqual(joints[1], -.4)

    def test_move_j_homing_switches_from_move_p_and_sends_zero_targets(self):
        calls, ready = [], []
        joints = [0., 20., -10., 0., 0., 0.]
        status = NS(time_stamp=time.time(),
                    arm_status=NS(ctrl_mode=1, mode_feed=receiver.MOVE_P,
                                  teach_status=0))
        node = fake_receiver(
            teleop_state=receiver.TeleopState.WAITING,
            homing_started=None, homing_settled_since=None,
            last_move_j_refresh=float('-inf'), speed=25, installation_pos=2,
            mode_is_fresh=lambda: True,
            validate_feedback_joint_limits=lambda *args, **kwargs:
                self.fail('MOVE_J entry must not reject initial joints'),
            check_enable_feedback=lambda: ([0.] * 6, joints, status),
            piper=NS(GetArmEnableStatus=lambda: [True] * 6,
                     MotionCtrl_2=lambda *args: calls.append(('mode', args)),
                     JointCtrl=lambda *args: calls.append(('joint', args))),
            ready_pub=NS(publish=lambda msg: ready.append(msg.data)))
        receiver.PiperEndPoseNode.enable_tick(node)
        self.assertIs(node.teleop_state, receiver.TeleopState.HOMING)
        self.assertFalse(ready[-1])
        receiver.PiperEndPoseNode.send_command(node)
        self.assertEqual(calls, [
            ('mode', (1, receiver.MOVE_J, 25, 0, 0, 2)),
        ])
        status.arm_status.mode_feed = receiver.MOVE_J
        receiver.PiperEndPoseNode.send_command(node)
        self.assertEqual(calls[-1], ('joint', (0, 0, 0, 0, 0, 0)))
        self.assertIs(node.teleop_state, receiver.TeleopState.HOMING)
        self.assertIsNone(node.target)

    def test_move_j_homing_not_ready_until_zero(self):
        joints = [0., -.4, -1., 2., 0., 0.]
        status = NS(
            time_stamp=time.time(),
            arm_status=NS(ctrl_mode=1, mode_feed=receiver.MOVE_J, teach_status=0))
        calls, ready, accepted = [], [], []
        node = fake_receiver(
            teleop_state=receiver.TeleopState.HOMING,
            homing_started=time.monotonic(), homing_settled_since=None,
            last_move_j_refresh=time.monotonic(), mode_is_fresh=lambda: True,
            teleop_blocked=False, target=None,
            check_enable_feedback=lambda: ([0.] * 6, joints, status),
            piper=NS(GetArmEnableStatus=lambda: [True] * 6,
                     MotionCtrl_2=lambda *args: calls.append(('mode', args)),
                     JointCtrl=lambda *args: calls.append(('joint', args))),
            ready_pub=NS(publish=lambda msg: ready.append(msg.data)),
            accept_target=lambda values: accepted.append(values))
        node.teleop_callback(NS(data=[1., 0., 0., 0., 0., 0.]))
        self.assertFalse(accepted)
        self.assertIsNone(node.target)
        receiver.PiperEndPoseNode.send_command(node)
        self.assertIs(node.teleop_state, receiver.TeleopState.HOMING)
        self.assertEqual(calls[-1], ('joint', (0, 0, 0, 0, 0, 0)))
        self.assertIsNone(node.homing_settled_since)
        self.assertFalse(any(ready))

    def test_move_j_homing_reaches_ready_at_zero_and_syncs_zero_command(self):
        joints = [0.] * 6
        status = NS(
            time_stamp=time.time(),
            arm_status=NS(ctrl_mode=1, mode_feed=receiver.MOVE_J, teach_status=0))
        ready, calls = [], []
        node = fake_receiver(
            teleop_state=receiver.TeleopState.HOMING,
            homing_started=time.monotonic(), homing_settled_since=None,
            last_move_j_refresh=time.monotonic(), mode_is_fresh=lambda: True,
            move_j_homing_settle_time=.2,
            check_enable_feedback=lambda: ([0.] * 6, joints, status),
            piper=NS(GetArmEnableStatus=lambda: [True] * 6,
                     MotionCtrl_2=lambda *args: calls.append(('mode', args)),
                     JointCtrl=lambda *args: calls.append(('joint', args))),
            ready_pub=NS(publish=lambda msg: ready.append(msg.data)))
        receiver.PiperEndPoseNode.send_command(node)
        self.assertIs(node.teleop_state, receiver.TeleopState.HOMING)
        self.assertIsNotNone(node.homing_settled_since)
        node.homing_settled_since = time.monotonic() - .25
        receiver.PiperEndPoseNode.send_command(node)
        self.assertIs(node.teleop_state, receiver.TeleopState.READY)
        self.assertTrue(ready[-1])
        self.assertEqual(node.last_joint_command, [0] * 6)
        self.assertEqual(node.last_joint_velocity, [0.] * 6)
        self.assertTrue(node.teleop_blocked)

    def _j2_feedback_node(self, joints, calls):
        status = NS(arm_status=NS(ctrl_mode=1, mode_feed=receiver.MOVE_J, teach_status=0))
        node = fake_receiver(
            teleop_state=receiver.TeleopState.READY, teleop_blocked=False,
            target=[0.] * 6, last_target_time=time.monotonic(),
            check_enable_feedback=lambda: ([0.] * 6, joints, status),
            require_feedback=lambda ids, name, timeout: None,
            piper=NS(GetArmEnableStatus=lambda: [True] * 6,
                     JointCtrl=lambda *args: calls.append('joint'),
                     MotionCtrl_2=lambda *args: calls.append('mode'),
                     EnableArm=lambda *args: calls.append('enable')))
        node.check_ready = lambda: receiver.PiperEndPoseNode.check_ready(node)
        return node

    def test_j2_transient_stops_and_requires_new_centered_input(self):
        for entry in ('receive', 'send', 'session'):
            with self.subTest(entry=entry):
                joints, calls = [0., -.024, -.165, 0., 0., 0.], []
                node = self._j2_feedback_node(joints, calls)
                if entry == 'receive':
                    node.accept_target([0.] * 6)
                elif entry == 'send':
                    node.send_command()
                else:
                    node.enable_tick()
                self.assertIs(node.teleop_state, receiver.TeleopState.J2_PAUSED)
                self.assertIsNone(node.target)
                node.stop_callback(NS(data=False))
                node.send_command()
                self.assertTrue(node.teleop_blocked)
                node.enable_tick()
                joints[1] = 0.
                node.enable_tick()
                self.assertIs(node.teleop_state, receiver.TeleopState.J2_PAUSED)
                node.j2_recovered_at -= .11
                node.mode_sticks_neutral = False
                node.enable_tick()
                self.assertIs(node.teleop_state, receiver.TeleopState.J2_PAUSED)
                node.mode_sticks_neutral = True
                node.mode_joy_time = time.monotonic()
                node.enable_tick()
                self.assertIs(node.teleop_state, receiver.TeleopState.READY)
                self.assertTrue(node.teleop_blocked)
                self.assertIsNone(node.target)
                self.assertFalse(calls)

    def test_j2_pause_faults_without_motion_or_reenable(self):
        for failure in ('timeout', 'worse', 'recurrence', 'other_joint', 'disabled', 'stale'):
            with self.subTest(failure=failure):
                joints, calls = [0., -.024, -.165, 0., 0., 0.], []
                node = self._j2_feedback_node(joints, calls)
                node.send_command()
                self.assertIs(node.teleop_state, receiver.TeleopState.J2_PAUSED)
                if failure == 'timeout':
                    node.j2_pause_started -= .21
                elif failure == 'worse':
                    joints[1] = -.025
                elif failure == 'recurrence':
                    joints[1] = 0.
                    node.enable_tick()
                    joints[1] = -.001
                elif failure == 'other_joint':
                    joints[2] = .001
                elif failure == 'disabled':
                    node.piper.GetArmEnableStatus = lambda: [False] * 6
                else:
                    def stale():
                        raise receiver.FeedbackUnavailable('missing J2')
                    node.check_enable_feedback = stale
                node.enable_tick()
                self.assertIs(node.teleop_state, receiver.TeleopState.FAULT)
                self.assertFalse(calls)

    def test_teleop_still_rejects_negative_j2_and_latches(self):
        with self.assertRaisesRegex(RuntimeError, 'J2=-0.200'):
            receiver.joint_command_window(
                [0., -.2, -1., 0., 0., 0.], receiver.JOINT_LIMITS)
        status = NS(
            time_stamp=time.time(),
            arm_status=NS(ctrl_mode=1, mode_feed=receiver.MOVE_J, teach_status=0))
        ready_node = fake_receiver(
            joint_limit_tolerance_deg=0.0,
            check_enable_feedback=lambda: (
                [0.] * 6, [0., -.2, -1., 0., 0., 0.], status),
            piper=NS(GetArmEnableStatus=lambda: [True] * 6))
        with self.assertRaisesRegex(RuntimeError, 'J2=-0.200'):
            receiver.PiperEndPoseNode.check_ready(ready_node)
        faults, motion = [], []
        node = fake_receiver(
            teleop_state=receiver.TeleopState.READY, teleop_blocked=False,
            target=[0.] * 6, last_target_time=time.monotonic(),
            mode_is_fresh=lambda: True,
            check_ready=lambda: ([0.] * 6, [0., -.2, -1., 0., 0., 0.], status),
            piper=NS(JointCtrl=lambda *args: motion.append(args)),
            get_logger=lambda: NS(info=lambda *args, **kwargs: None,
                                  error=faults.append,
                                  warning=lambda *args, **kwargs: None))
        receiver.PiperEndPoseNode.send_command(node)
        self.assertIs(node.teleop_state, receiver.TeleopState.FAULT)
        self.assertFalse(motion)
        self.assertIn('J2=-0.200', faults[0])

    def test_move_p_entry_still_validates_joints_before_enable(self):
        enables = []
        status = NS(
            time_stamp=time.time(),
            arm_status=NS(ctrl_mode=0, mode_feed=0, teach_status=0))

        def validate(joints, margin=0.0):
            receiver.validate_joint_angles(joints, margin=margin)

        node = fake_receiver(
            control_backend='move_p', use_move_p=lambda: True,
            auto_enable_on_mode=True,
            check_enable_feedback=lambda: (
                [0.] * 6, [0., -.4, -1., 0., 0., 0.], status),
            validate_feedback_joint_limits=validate,
            piper=NS(GetArmEnableStatus=lambda: [False] * 6,
                     EnableArm=lambda *args: enables.append(args)))
        receiver.PiperEndPoseNode.enable_tick(node)
        self.assertIs(node.teleop_state, receiver.TeleopState.FAULT)
        self.assertFalse(enables)

    def test_homing_timeout_and_feedback_loss_lock(self):
        for scenario in ('timeout', 'feedback'):
            with self.subTest(scenario=scenario):
                faults, ready, calls = [], [], []
                status = NS(
                    time_stamp=time.time(),
                    arm_status=NS(ctrl_mode=1, mode_feed=receiver.MOVE_J,
                                  teach_status=0))
                if scenario == 'timeout':
                    def feedback():
                        return [0.] * 6, [0., -5., -1., 0., 0., 0.], status
                else:
                    def feedback():
                        raise receiver.FeedbackUnavailable('homing feedback lost')
                node = fake_receiver(
                    teleop_state=receiver.TeleopState.HOMING,
                    homing_started=(
                        time.monotonic() - 16. if scenario == 'timeout' else
                        time.monotonic()),
                    homing_settled_since=None,
                    last_move_j_refresh=time.monotonic(),
                    mode_is_fresh=lambda: True,
                    check_enable_feedback=feedback,
                    piper=NS(GetArmEnableStatus=lambda: [True] * 6,
                             MotionCtrl_2=lambda *args: calls.append(('mode', args)),
                             JointCtrl=lambda *args: calls.append(('joint', args))),
                    ready_pub=NS(publish=lambda msg: ready.append(msg.data)),
                    get_logger=lambda: NS(info=lambda *args, **kwargs: None,
                                          error=faults.append,
                                          warning=lambda *args, **kwargs: None))
                receiver.PiperEndPoseNode.send_command(node)
                self.assertIs(node.teleop_state, receiver.TeleopState.FAULT)
                self.assertFalse(ready[-1])
                if scenario == 'timeout':
                    self.assertIn('timed out', faults[0])
                    self.assertFalse(calls)
                else:
                    self.assertIn('homing feedback lost', faults[0])

    def test_enable_sequence_fault_timeout_and_exit(self):
        for scenario in ('success', 'fault', 'timeout', 'exit', 'waiting', 'sticks_off_center',
                         'auto_enable_disabled'):
            with self.subTest(scenario=scenario):
                enables, states = [], []
                enabled = [False] * 6
                node = fake_receiver(mode_sticks_neutral=scenario != 'sticks_off_center',
                                     auto_enable_on_mode=scenario != 'auto_enable_disabled',
                                     target=[0.] * 6,
                                     move_j_homing_settle_time=0.0,
                                     piper=NS(GetArmEnableStatus=lambda: enabled,
                                              EnableArm=lambda *args: enables.append(args),
                                              MotionCtrl_2=lambda *args: None,
                                              JointCtrl=lambda *args: None),
                                     ready_pub=NS(publish=states.append))
                if scenario == 'fault':
                    def fail():
                        raise RuntimeError('bad communication')
                    node.check_enable_feedback = fail
                if scenario == 'waiting':
                    node.enable_started -= 100.
                    node.feedback_wait_started = None
                    def unavailable():
                        raise receiver.FeedbackUnavailable('waiting for feedback')
                    node.check_enable_feedback = unavailable
                if scenario == 'timeout':
                    node.enable_started -= 6.
                if scenario == 'exit':
                    node.mode_active = False
                receiver.PiperEndPoseNode.enable_tick(node)
                if scenario == 'success':
                    self.assertEqual(enables, [(7, 2)])
                    self.assertFalse(states[-1].data)
                    enabled[:] = [True] * 6
                    receiver.PiperEndPoseNode.enable_tick(node)
                    self.assertIs(node.teleop_state, receiver.TeleopState.HOMING)
                    self.assertFalse(states[-1].data)
                    receiver.PiperEndPoseNode.send_command(node)
                    receiver.PiperEndPoseNode.send_command(node)
                    self.assertIs(node.teleop_state, receiver.TeleopState.READY)
                    self.assertTrue(states[-1].data)
                    node.mode_active = False
                    receiver.PiperEndPoseNode.enable_tick(node)
                    self.assertIsNone(node.target)
                    self.assertEqual(len(enables), 1)  # no disable on exit
                else:
                    self.assertFalse(enables)
                    self.assertFalse(states[-1].data)
                    if scenario == 'waiting':
                        self.assertIs(node.teleop_state, receiver.TeleopState.WAITING)
                        node.feedback_wait_started -= 6.
                        receiver.PiperEndPoseNode.enable_tick(node)
                        self.assertIs(node.teleop_state, receiver.TeleopState.FAULT)

    def test_feedback_fault_cannot_resume_without_mode_exit_and_neutral(self):
        for discover in ('accept_target', 'send_command', 'enable_tick', 'publish_state'):
            with self.subTest(discover=discover):
                def stale():
                    raise receiver.FeedbackUnavailable('pose feedback lost')

                ready, motion, faults = [], [], []
                node = fake_receiver(
                    teleop_state=receiver.TeleopState.READY, teleop_blocked=False,
                    target=[0.] * 6, last_target_time=time.monotonic(), check_ready=stale,
                    check_enable_feedback=stale, check_feedback_family=stale,
                    had_standard_feedback=False, move_j_homing_settle_time=0.0,
                    piper=NS(GetArmEnableStatus=lambda: [True] * 6,
                             MotionCtrl_2=lambda *args: None,
                             JointCtrl=lambda *args: motion.append(args)),
                    ready_pub=NS(publish=lambda msg: ready.append(msg.data)),
                    get_logger=lambda: NS(info=lambda _: None, error=faults.append,
                                          warning=lambda *args, **kwargs: None),
                )
                if discover == 'accept_target':
                    node.accept_target([0.] * 6)
                else:
                    getattr(node, discover)()
                self.assertIs(node.teleop_state, receiver.TeleopState.FAULT)
                self.assertIsNone(node.target)
                self.assertFalse(ready[-1])
                self.assertIn('pose feedback lost', faults[0])
                node.check_enable_feedback = lambda: (
                    [0.] * 6, [0.] * 6,
                    NS(arm_status=NS(ctrl_mode=1, mode_feed=1, teach_status=0)))
                node.mode_callback(NS(axes=[0.] * 7 + [-1.]))
                node.enable_tick()
                node.stop_callback(NS(data=False))
                node.teleop_callback(NS(data=[0.] * 6))
                node.send_command()
                self.assertIs(node.teleop_state, receiver.TeleopState.FAULT)
                self.assertTrue(node.teleop_blocked)
                self.assertFalse(motion)

                node.mode_callback(NS(axes=[0.] * 8))
                node.mode_callback(NS(axes=[1.] + [0.] * 6 + [-1.]))
                node.enable_tick()
                self.assertIs(node.teleop_state, receiver.TeleopState.WAITING)
                node.mode_callback(NS(axes=[0.] * 7 + [-1.]))
                node.enable_tick()
                self.assertIs(node.teleop_state, receiver.TeleopState.HOMING)
                node.mode_joy_time = time.monotonic()
                receiver.PiperEndPoseNode.send_command(node)
                receiver.PiperEndPoseNode.send_command(node)
                self.assertIs(node.teleop_state, receiver.TeleopState.READY)
                self.assertTrue(ready[-1])
                self.assertTrue(node.teleop_blocked)
                self.assertIsNone(node.target)
                self.assertTrue(motion)
                self.assertTrue(all(args == (0, 0, 0, 0, 0, 0) for args in motion))

    def test_joint_limits_report_exact_joint_and_piper_j6(self):
        receiver.validate_joint_angles([0., 0., 0., 0., 0., 170.])
        with self.assertRaisesRegex(RuntimeError, 'J6=175.000'):
            receiver.validate_joint_angles([0., 0., 0., 0., 0., 175.])
        with self.assertRaisesRegex(RuntimeError, 'J2=-0.200'):
            receiver.validate_joint_angles([0., -.2, -1., 0., 0., 0.])
        with self.assertRaisesRegex(RuntimeError, 'J3=nan'):
            receiver.validate_joint_angles([0., 1., float('nan'), 0., 0., 0.])
        with self.assertRaisesRegex(RuntimeError, 'J2=0.000'):
            receiver.validate_joint_angles([0.] * 6, margin=.1)

    def test_startup_tolerance_allows_zero_offset_but_motion_windows_stay_strict(self):
        receiver.validate_joint_angles([0., -.3, -1., 0., 0., 0.], tolerance=.5)
        receiver.validate_joint_angles([0.] * 6, margin=.1, tolerance=.5)
        with self.assertRaisesRegex(RuntimeError, 'J2=-0.600'):
            receiver.validate_joint_angles([0., -.6, -1., 0., 0., 0.], tolerance=.5)
        with self.assertRaisesRegex(RuntimeError, 'J2=-0.300'):
            receiver.joint_command_window([0., -.3, -1., 0., 0., 0.], receiver.JOINT_LIMITS)

    def test_ready_requires_neutral_again(self):
        self.joy(); self.tick()
        self.node.target = list(self.node.current)
        arm.PiperJoyPoseNode.on_ready(self.node, NS(data=False))
        self.assertIsNone(self.node.target)
        self.axes[2] = 1.; self.joy()
        arm.PiperJoyPoseNode.on_ready(self.node, NS(data=True))
        count = len(self.out)
        self.tick()
        self.assertEqual(len(self.out), count)
        self.axes[2] = 0.; self.joy(); self.tick()
        self.assertEqual(len(self.out), count)
        self.axes[2] = 1.; self.joy(); self.tick()
        self.assertEqual(len(self.out), count + 1)

    def test_freshness_requires_every_frame(self):
        from piper_titati.feedback_health import stale_frames
        now = time.monotonic()
        seen = {0x2A2: now, 0x2A3: now}
        ids = list(range(0x2A2, 0x2A5))
        self.assertEqual(stale_frames(seen, ids, now), [0x2A4])
        seen[0x2A4] = now
        self.assertFalse(stale_frames(seen, ids, now))
        seen[0x2A3] -= 1.
        self.assertEqual(stale_frames(seen, ids, now), [0x2A3])
        self.assertEqual(stale_frames(seen, ids, now, error=True), ids)
        self.assertTrue(stale_frames({1: now-.6}, [1], now, timeout=.5))
        self.assertFalse(stale_frames({1: now-.6}, [1], now, timeout=1.0))

    def test_trajectory_cancel_requested_before_goal_acceptance(self):
        from concurrent.futures import Future
        from math import radians

        acceptance = Future()
        result = Future()
        goals, cancellations = [], []
        handle = NS(accepted=True, get_result_async=lambda: result,
                    cancel_goal_async=lambda: cancellations.append(True))
        def send(goal):
            goals.append(goal)
            return acceptance

        node = NS(trajectory=NS(send_goal_async=send), trajectory_goal=None,
                  trajectory_joint_names=[f"arm_joint{i}" for i in range(1, 7)],
                  trajectory_pending=None, trajectory_cancelled=False)
        node.cancel_trajectory = lambda: receiver.PiperEndPoseNode.cancel_trajectory(node)
        receiver.PiperEndPoseNode.send_trajectory(node, [1000, 0, 0, 0, 0, 0])
        self.assertEqual(goals[0].trajectory.joint_names, node.trajectory_joint_names)
        self.assertAlmostEqual(goals[0].trajectory.points[0].positions[0], radians(1))
        self.assertEqual(goals[0].trajectory.points[0].time_from_start.nanosec, 250000000)
        node.cancel_trajectory()
        self.assertEqual(cancellations, [])
        acceptance.set_result(handle)
        self.assertEqual(cancellations, [True])
        result.set_result(NS(status=5, result=NS(error_code=0)))
        self.assertIsNone(node.trajectory_pending)

    def test_sdk_motion_send_failure_is_recorded_and_propagated(self):
        attempts = []
        send = receiver.trace_can_sender(lambda *_: 'failed', attempts, 'ok')
        with self.assertRaisesRegex(RuntimeError, '0x156'):
            send(0x156, bytes(8))
        self.assertEqual(attempts[-1][1:], ('0x156', '0000000000000000', 'failed'))
        self.assertEqual(send(0x472, bytes(8)), 'failed')

    def test_firmware_readback_requires_angle_and_acceleration_for_each_axis(self):
        import struct

        frames = []
        for joint in range(1, 7):
            frames.append(struct.pack('=IB3x8s', 0x473, 8,
                                      struct.pack('>BhhHB', joint, 100, -100, 300, 0)))
            if joint != 6:
                frames.append(struct.pack('=IB3x8s', 0x47c, 8,
                                          struct.pack('>BH5x', joint, 500)))

        def receive(_):
            if not frames:
                raise BlockingIOError
            return frames.pop(0)

        readback = NS(bus=NS(recv=receive), responses={},
                      pending={(can_id, joint) for can_id in (0x473, 0x47c)
                               for joint in range(1, 7)})
        with self.assertRaises(receiver.FeedbackUnavailable):
            receiver.LimitReadback.collect(readback)
        self.assertEqual(readback.pending, {(0x47c, 6)})
        frames.append(struct.pack('=IB3x8s', 0x47c, 8, struct.pack('>BH5x', 6, 65535)))
        with self.assertRaisesRegex(RuntimeError, 'Invalid fresh firmware limit J6'):
            receiver.LimitReadback.collect(readback)
        frames.append(struct.pack('=IB3x8s', 0x47c, 8, struct.pack('>BH5x', 6, 500)))
        receiver.LimitReadback.collect(readback)
        limits = receiver.LimitReadback.validate(readback)
        self.assertEqual(limits['J1']['max_deg'], 10.)
        self.assertEqual(limits['J6']['acc_raw'], 500)

    def test_relative_yaw_feedback_wrap_keeps_translation_available(self):
        self.node.limits_anchored = True
        self.node.config['lower'] = [50., -50., 150., -205.]
        self.node.config['upper'] = [150., 50., 250., -145.]
        arm.PiperJoyPoseNode.on_pose(self.node, NS(data=[100., 0., 200., 0., 0., 179.5]))
        self.assertAlmostEqual(self.node.current[5], -180.5)
        self.node.active = True
        self.node.neutral_required = False
        self.node.velocity = [1., 0., 0., 0.]
        self.node.joy_time = time.monotonic()
        self.tick()
        self.assertGreater(self.out[-1].data[0], 100.)
        self.assertAlmostEqual(self.out[-1].data[5], -180.5)

    def test_tracking_headroom_slows_push_and_allows_reverse(self):
        current = [100., 0., 200., 0., 0., 30.]
        target = [101.5, 0., 200., 0., 0., 31.5]
        bounds = ([50., -50., 150., 0.], [150., 50., 250., 60.])
        forward = arm.integrate(target, current, [10., 0., 0., 5.], .02, *bounds)
        self.assertGreater(forward[0], target[0])
        self.assertLess(forward[0] - target[0], .2)
        self.assertGreater(forward[0] - target[0], .1)
        self.assertEqual(arm.tracking_scale(1.3, arm.LINEAR_SLOWDOWN_WIDTH), 1.)
        self.assertLess(forward[5] - target[5], .05)
        reverse = arm.integrate(target, current, [-10., 0., 0., -5.], .02, *bounds)
        self.assertAlmostEqual(reverse[0], 101.3)
        self.assertAlmostEqual(reverse[5], 31.4)
        for _ in range(200):
            target = arm.integrate(target, current, [10., 0., 0., 5.], .02, *bounds)
        self.assertLessEqual(target[0] - current[0], arm.TRACKING_LEAD + 1e-9)
        self.assertLessEqual(target[5] - current[5], arm.TRACKING_LEAD + 1e-9)

    def test_move_p_sends_official_mode_then_pose_without_joint_ik(self):
        calls = []
        target = [100_250, 0, 200_000, 0, 85_000, 0]
        raw = [100_000, 0, 200_000, 0, 85_000, 0]
        status = NS(arm_status=NS(
            ctrl_mode=1, mode_feed=receiver.MOVE_P, teach_status=0))
        node = fake_receiver(
            control_backend='move_p', use_move_p=lambda: True,
            target=target, last_target_time=time.monotonic(),
            teleop_state=receiver.TeleopState.READY, teleop_blocked=False,
            max_step_mm=.5, max_rotation_deg=.5, speed=20, installation_pos=1,
            move_p_tracking_mm=2., move_p_tracking_deg=2., move_p_settle_timeout=2.,
            last_move_p_target=None, move_p_target_since=None, last_send_time=None,
            send_window_start=time.monotonic(), send_window_count=0, max_send_gap=0.,
            check_ready=lambda: (raw, [0.] * 6, status), mode_is_fresh=lambda: True,
            piper=NS(GetArmStatus=lambda: status,
                     MotionCtrl_2=lambda *args: calls.append(('mode', args)),
                     EndPoseCtrl=lambda *args: calls.append(('pose', args)),
                     JointCtrl=lambda *args: self.fail('MOVE_P must not send joint targets')),
            get_logger=lambda: NS(info=lambda *args, **kwargs: None,
                                  warning=lambda *args, **kwargs: None,
                                  error=lambda *args, **kwargs: None))
        receiver.PiperEndPoseNode.send_command(node)
        self.assertEqual(calls, [
            ('mode', (1, receiver.MOVE_P, 20, 0, 0, 1)),
            ('pose', tuple(target)),
        ])
        self.assertEqual(node.last_move_p_target, tuple(target))
        self.assertIsNotNone(node.last_send_time)

    def test_move_p_rejects_wrong_mode_and_latches_fault(self):
        faults, calls = [], []
        raw = [100_000] * 6
        status = NS(arm_status=NS(
            ctrl_mode=1, mode_feed=receiver.MOVE_J, teach_status=0))
        node = fake_receiver(
            control_backend='move_p', use_move_p=lambda: True,
            target=[100_000] * 6, last_target_time=time.monotonic(),
            teleop_state=receiver.TeleopState.READY, teleop_blocked=False,
            max_step_mm=.5, max_rotation_deg=.5, speed=20, installation_pos=1,
            move_p_tracking_mm=2., move_p_tracking_deg=2., move_p_settle_timeout=2.,
            last_move_p_target=None, move_p_target_since=None,
            check_ready=lambda: (raw, [0.] * 6, status), mode_is_fresh=lambda: True,
            piper=NS(GetArmStatus=lambda: status,
                     MotionCtrl_2=lambda *args: calls.append(args)),
            get_logger=lambda: NS(info=lambda *args, **kwargs: None, error=faults.append))
        receiver.PiperEndPoseNode.send_command(node)
        self.assertIs(node.teleop_state, receiver.TeleopState.FAULT)
        self.assertIsNone(node.target)
        self.assertFalse(calls)
        self.assertIn('MOVE_P', faults[0])

    def test_move_p_unchanged_target_must_settle(self):
        raw = [105_000, 100_000, 100_000, 0, 0, 0]
        status = NS(arm_status=NS(
            ctrl_mode=1, mode_feed=receiver.MOVE_P, teach_status=0))
        node = fake_receiver(
            control_backend='move_p', use_move_p=lambda: True,
            target=[103_000, 100_000, 100_000, 0, 0, 0], last_target_time=time.monotonic(),
            teleop_state=receiver.TeleopState.READY, teleop_blocked=False,
            max_step_mm=.5, max_rotation_deg=.5, speed=20, installation_pos=1,
            move_p_tracking_mm=2., move_p_tracking_deg=2., move_p_settle_timeout=2.,
            last_move_p_target=(103_000, 100_000, 100_000, 0, 0, 0),
            move_p_target_since=time.monotonic() - 3.,
            check_ready=lambda: (raw, [0.] * 6, status), mode_is_fresh=lambda: True,
            piper=NS(GetArmStatus=lambda: status,
                     MotionCtrl_2=lambda *args: self.fail('unsettled target must not be resent')),
            get_logger=lambda: NS(info=lambda *args, **kwargs: None, error=lambda *args: None))
        receiver.PiperEndPoseNode.send_command(node)
        self.assertIs(node.teleop_state, receiver.TeleopState.FAULT)
        self.assertIsNone(node.target)

    def test_move_p_ready_uses_measured_pose_and_waits_for_mode_feedback(self):
        sent = []
        status = NS(time_stamp=0., arm_status=NS(
            ctrl_mode=0, mode_feed=0, teach_status=0))
        node = NS(trajectory=None, seed_time=None, speed=5, installation_pos=1,
                  control_backend='move_p', use_move_p=lambda: True,
                  get_pose_raw=lambda: [56_127, 0, 215_000, 0, 85_000, 0],
                  piper=NS(GetArmStatus=lambda: status,
                           MotionCtrl_2=lambda *args: sent.append(('mode', args)),
                           EndPoseCtrl=lambda *args: sent.append(('pose', args)),
                           JointCtrl=lambda *args: self.fail('MOVE_P must not seed joints')))
        node.hold_pose = lambda hold: receiver.PiperEndPoseNode.hold_pose(node, hold)
        prepare = receiver.PiperEndPoseNode.prepare_control_mode
        self.assertFalse(prepare(node, [False]*6))
        self.assertEqual(sent, [
            ('mode', (1, receiver.MOVE_P, 5, 0, 0, 1)),
            ('pose', (56_127, 0, 215_000, 0, 85_000, 0)),
        ])
        self.assertFalse(prepare(node, [False]*6))
        # Like the official example, an already-enabled arm may enter MOVE_P
        # while holding its measured pose; readiness waits for mode_feed.
        self.assertFalse(prepare(node, [True]*6))
        self.assertEqual(sent[-2:], [
            ('mode', (1, receiver.MOVE_P, 5, 0, 0, 1)),
            ('pose', (56_127, 0, 215_000, 0, 85_000, 0)),
        ])
        status.time_stamp = node.seed_time + .01
        status.arm_status.ctrl_mode = 1
        self.assertTrue(prepare(node, [False]*6))
        self.assertEqual(sent[-2:], [
            ('mode', (1, receiver.MOVE_P, 5, 0, 0, 1)),
            ('pose', (56_127, 0, 215_000, 0, 85_000, 0)),
        ])

    def test_receiver_command_expires(self):
        node = fake_receiver(target=[0.] * 6, last_target_time=time.monotonic() - 1.)
        node.send_command()
        self.assertIsNone(node.target)

    def test_move_j_homing_transitions_to_ready_pose_and_unlocks_all_directions(self):
        ready_pose = [0.0, 3.0, -5.0, 0.0, 2.0, 0.0]
        ready_mdeg = (0, 3000, -5000, 0, 2000, 0)
        joints = [0.0] * 6
        status = NS(
            time_stamp=time.time(),
            arm_status=NS(ctrl_mode=1, mode_feed=receiver.MOVE_J, teach_status=0))
        ready, calls = [], []
        node = fake_receiver(
            teleop_state=receiver.TeleopState.HOMING,
            homing_phase='zero',
            homing_started=time.monotonic(), homing_settled_since=None,
            last_move_j_refresh=time.monotonic(), mode_is_fresh=lambda: True,
            move_j_homing_settle_time=.2,
            move_j_ready_joints_deg=ready_pose,
            check_enable_feedback=lambda: ([0.] * 6, joints, status),
            piper=NS(GetArmEnableStatus=lambda: [True] * 6,
                     MotionCtrl_2=lambda *args: calls.append(('mode', args)),
                     JointCtrl=lambda *args: calls.append(('joint', args))),
            ready_pub=NS(publish=lambda msg: ready.append(msg.data)))
        # Phase 1: settle at zero -> transitions to ready-pose phase, not READY yet.
        node.send_command()
        self.assertEqual(calls[-1], ('joint', (0, 0, 0, 0, 0, 0)))
        node.homing_settled_since = time.monotonic() - .25
        node.send_command()
        self.assertIs(node.teleop_state, receiver.TeleopState.HOMING)
        self.assertEqual(node.homing_phase, 'ready')
        self.assertIsNone(node.homing_settled_since)
        self.assertFalse(any(ready))
        # Phase 2: streams ready pose and stays HOMING until feedback reaches it.
        node.send_command()
        self.assertEqual(calls[-1], ('joint', ready_mdeg))
        self.assertIsNone(node.homing_settled_since)
        joints[:] = ready_pose
        node.send_command()
        self.assertIs(node.teleop_state, receiver.TeleopState.HOMING)
        self.assertIsNotNone(node.homing_settled_since)
        node.homing_settled_since = time.monotonic() - .25
        node.send_command()
        self.assertIs(node.teleop_state, receiver.TeleopState.READY)
        self.assertIsNone(node.homing_phase)
        self.assertTrue(ready[-1])
        self.assertEqual(node.last_joint_command, list(ready_mdeg))
        self.assertTrue(node.teleop_blocked)

        # Every teleop direction from the default Ready Pose produces real motion.
        fk = receiver.C_PiperForwardKinematics(1)
        origin = receiver.fk_pose(fk, ready_pose)
        for delta in (
            [1, 0, 0, 0, 0, 0], [-1, 0, 0, 0, 0, 0],
            [0, 1, 0, 0, 0, 0], [0, -1, 0, 0, 0, 0],
            [0, 0, 1, 0, 0, 0], [0, 0, -1, 0, 0, 0],
            [0, 0, 0, 0, 0, 1], [0, 0, 0, 0, 0, -1],
        ):
            goal = [m + d for m, d in zip(origin, delta)]
            cmd = receiver.teleop_joint_step(
                fk, ready_pose, origin, goal, receiver.JOINT_LIMITS,
                previous=list(ready_mdeg))
            self.assertNotEqual(cmd, list(ready_mdeg))

    def test_move_j_ready_pose_timeout_and_enable_loss_latch_fault(self):
        status = NS(
            time_stamp=time.time(),
            arm_status=NS(ctrl_mode=1, mode_feed=receiver.MOVE_J, teach_status=0))
        for case, enabled, age in (
            ('timeout', [True] * 6, 16.0),
            ('enable', [True] * 5 + [False], 0.0),
        ):
            with self.subTest(case=case):
                node = fake_receiver(
                    teleop_state=receiver.TeleopState.HOMING,
                    homing_phase='ready',
                    homing_started=time.monotonic() - age,
                    homing_settled_since=None,
                    last_move_j_refresh=time.monotonic(),
                    mode_is_fresh=lambda: True,
                    move_j_ready_joints_deg=[0.0, 20.0, -30.0, 0.0, 10.0, 0.0],
                    check_enable_feedback=lambda: ([0.] * 6, [0.] * 6, status),
                    piper=NS(GetArmEnableStatus=lambda: enabled,
                             MotionCtrl_2=lambda *args: None,
                             JointCtrl=lambda *args: None))
                node.send_command()
                self.assertIs(node.teleop_state, receiver.TeleopState.FAULT)
                self.assertIsNone(node.homing_phase)
                self.assertFalse(node.mode_armed)


if __name__ == '__main__':
    unittest.main()
