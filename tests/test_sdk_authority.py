import io
import json
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from control_app.controller import Controller
from control_app.native import JoystickOverride, NativeError, NativeRobot
from control_app.server import Handler
from control_app.storage import AppError, Storage


STATUS_FLAGS = {
    'MajorErrorOccured': 'Major robot error',
    'WarningLowVoltage': 'Low voltage',
    'WarningOverchargeForce': 'Arm overload',
    'WarningOverchargeFingers': 'Gripper overload',
    'CartesianFaultState': 'Cartesian controller fault',
}


class SimulatedSDK:
    """Replace every SDK call used by the tests; never load a USB library."""

    def __init__(self):
        self.now = 100.0
        self.physical_mode = 2
        self.api_mode = 2
        self.api_owned = False
        self.joints = [0.0] * 6
        self.flags = set()
        self.joystick = False
        self.nonfinite = False
        self.failures = {}
        self.calls = []
        self.points = []

    @property
    def control_mode(self):
        return self.api_mode if self.api_owned else self.physical_mode

    @control_mode.setter
    def control_mode(self, value):
        if self.api_owned:
            self.api_mode = value
        else:
            self.physical_mode = value

    def function(self, name):
        def call(*args):
            self.calls.append(name)
            code = self.failures.get(name, 1)
            if code != 1:
                return code
            if name == 'GetQuickStatus':
                status = args[0]._obj
                for index in range(1, 4):
                    setattr(status, 'Finger%dStatus' % index, 1)
                status.ControlActiveModule = self.control_mode
                status.CartesianFaultState = int('CartesianFaultState' in self.flags)
            elif name == 'SetAngularControl':
                self.control_mode = 2
            elif name == 'SetCartesianControl':
                self.control_mode = 3
            elif name == 'StartControlAPI':
                self.api_owned = True
            elif name == 'StopControlAPI':
                self.api_owned = False
            elif name == 'GetAngularPosition':
                position = args[0]._obj
                for index, angle in enumerate(self.joints, 1):
                    setattr(position.Actuators, 'Actuator%d' % index, angle)
            elif name == 'GetGeneralInformations':
                general = args[0]._obj
                general.Controller = 2 if self.api_owned else 0
                general.ConnectedActuatorCount = 9
                general.SupplyVoltage = 24
                if self.nonfinite:
                    general.TotalCurrent = float('nan')
                for flag in self.flags - {'CartesianFaultState'}:
                    setattr(general.ActualSystemStatus, flag, 1)
            elif name == 'GetJoystickValueSpecific':
                args[1]._obj.InclineLeftRight = 1 if self.joystick else 0
            elif name in ('SendBasicTrajectory', 'SendAdvanceTrajectory'):
                point = args[0]
                self.points.append((point.Position.Type, point.Position.Actuators.Actuator1,
                                    point.Position.CartesianPosition.X, point.Position.Fingers.Finger1))
            return 1
        return call


class SDKAuthorityTests(unittest.TestCase):
    def setUp(self):
        self.sdk = SimulatedSDK()
        self.time_patch = patch('control_app.native.time.monotonic', lambda: self.sdk.now)
        self.time_patch.start()
        self.addCleanup(self.time_patch.stop)
        self.robot = NativeRobot()
        self.robot.connected = self.robot.initialized = True
        self.robot.serial, self.robot.model = 'TestRobot001', 'Simulated Jaco'
        self.robot.identity_verified = True
        self.robot.identity_aliases = (self.robot.serial,)
        self.robot._inventory_count = 9
        self.robot._presets = {
            preset: {'joints': [30.0] * 6, 'tolerances': [1.0] * 6}
            for preset in ('home', 'retract')
        }
        functions = (
            'GetJoystickValueSpecific', 'GetQuickStatus', 'GetGeneralInformations',
            'GetAngularPosition', 'GetAngularVelocity', 'GetCartesianPosition',
            'GetGlobalTrajectoryInfo', 'StartControlAPI', 'StopControlAPI',
            'EraseAllTrajectories', 'SetAngularControl', 'SetCartesianControl',
            'SetFrameType', 'SendBasicTrajectory', 'SendAdvanceTrajectory',
            'SendJoystickCommand', 'CloseAPI',
        )
        self.robot.functions = {name: self.sdk.function(name) for name in functions}
        self.robot.connect = self.robot.read
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.controller = Controller(lambda: self.robot, Storage(self.directory.name),
                                     clock=lambda: self.sdk.now, autostart=False)
        self.addCleanup(self.controller.close)
        self.client = 'test-browser'
        self.token = self.controller.register(self.client)

    def tick(self, elapsed=0.06):
        self.sdk.now += elapsed
        self.controller.tick()

    def jog(self, group='joint'):
        return self.controller.command(self.client, {
            'action': 'jog', 'group': group, 'axis': 0, 'direction': -1,
            'speed': 10, 'jog_id': 'jog-1',
        })

    def test_every_status_flag_allows_native_control_and_reports_truthful_feedback(self):
        for flag, label in STATUS_FLAGS.items():
            with self.subTest(flag=flag):
                self.sdk.flags = {flag}
                self.robot.set_frame(1)
                self.robot.start('joint')
                self.robot.send_velocity(joints=[-10.0] + [0.0] * 5)
                self.robot.send_position('joint', [30.0] * 6)
                self.assertIn(label, self.robot.previous['fault_reasons'])
                self.assertTrue(self.robot.previous['fault'])
                self.assertFalse(self.robot._telemetry_fault)
                self.robot.stop()
        self.assertEqual(self.sdk.calls.count('SendAdvanceTrajectory'), len(STATUS_FLAGS))

    def test_status_flags_do_not_interrupt_refresh_in_either_joystick_telemetry_path(self):
        self.sdk.flags = set(STATUS_FLAGS)
        for specific in (True, False):
            with self.subTest(controller_specific=specific):
                if not specific:
                    del self.robot.functions['GetJoystickValueSpecific']
                refresh = Mock()
                self.robot.read(refresh)
                self.assertGreaterEqual(refresh.call_count, 4)
                self.assertFalse(self.robot._telemetry_fault)

    def test_initial_overload_allows_web_jog_in_all_coordinate_systems(self):
        self.sdk.flags = {'WarningOverchargeForce'}
        self.tick()
        state = self.controller.state()
        self.assertTrue(state['ready'])
        self.assertEqual(state['status'], 'Warning')
        self.assertEqual(state['warning'], 'Arm overload')
        self.assertEqual(state['error'], '')
        for group, point_type, coordinate in (('joint', 8, 1), ('cartesian', 7, 2), ('gripper', 8, 3)):
            with self.subTest(group=group):
                self.assertTrue(self.jog(group)['accepted'])
                self.tick()
                self.assertIsNotNone(self.controller.operation)
                self.assertEqual(self.sdk.points[-1][0], point_type)
                self.assertLess(self.sdk.points[-1][coordinate], 0)
                self.controller.command(self.client, {'action': 'stop'})
                self.tick()

    def test_warning_appearing_during_jog_neither_stops_nor_blocks_streaming(self):
        self.tick()
        self.jog()
        self.tick()
        self.sdk.flags = {'WarningOverchargeForce'}
        self.sdk.calls.clear()
        self.robot.fault_diagnostics = Mock(side_effect=AssertionError('Would block streaming'))
        self.tick()
        self.tick()
        self.assertTrue(self.controller.state()['ready'])
        self.assertTrue(self.controller.state()['busy'])
        self.assertEqual(self.controller.state()['warning'], 'Arm overload')
        self.assertIn('SendBasicTrajectory', self.sdk.calls)
        self.assertNotIn('StopControlAPI', self.sdk.calls)
        self.robot.fault_diagnostics.assert_not_called()
        self.assertTrue(self.controller.diagnostic_log)
        self.assertEqual(self.controller.diagnostic_error, '')

    def test_warning_clears_without_restarting_or_losing_active_motion(self):
        self.sdk.flags = {'WarningOverchargeForce'}
        self.tick()
        self.jog()
        self.tick()
        motion = self.controller.operation
        message = self.controller.message
        self.sdk.flags.clear()
        self.sdk.calls.clear()
        self.tick()
        self.assertIs(self.controller.operation, motion)
        self.assertEqual(self.controller.message, message)
        self.assertEqual(self.controller.state()['warning'], '')
        self.assertIsNone(self.controller.fault_key)
        self.assertNotIn('StartControlAPI', self.sdk.calls)
        self.assertNotIn('StopControlAPI', self.sdk.calls)

    def test_home_and_retract_remain_executable_with_warning(self):
        self.sdk.flags = {'CartesianFaultState', 'WarningOverchargeForce'}
        self.tick()
        for preset in ('home', 'retract'):
            with self.subTest(preset=preset):
                self.controller.command(self.client, {'action': preset})
                self.tick()
                self.assertIn('SendAdvanceTrajectory', self.sdk.calls)
                self.assertIsNotNone(self.controller.operation)
                self.controller.command(self.client, {'action': 'stop'})
                self.tick()

    def test_flow_native_position_command_is_sent_with_warning(self):
        self.sdk.flags = {'WarningOverchargeForce'}
        self.tick()
        self.controller.storage.save('positions', 'Target', {
            'name': 'Target', 'joints': [30.0] * 6, 'cartesian': [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            'gripper': [0.0, 0.0], 'serial': self.robot.serial, 'model': self.robot.model,
        })
        self.controller.command(self.client, {'action': 'flow', 'steps': [{'position': 'Target', 'motion': 'joint'}]})
        self.tick()
        self.assertIn('SendAdvanceTrajectory', self.sdk.calls)
        self.assertTrue(self.controller.state()['busy'])
        self.assertTrue(self.controller.state()['ready'])

    def test_sequence_modes_send_the_selected_sdk_coordinate_type(self):
        self.tick()
        self.controller.storage.save('positions', 'Target', {
            'name': 'Target', 'joints': [30.0] * 6,
            'cartesian': [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            'gripper': [0.0, 0.0], 'serial': self.robot.serial, 'model': self.robot.model,
        })
        for settings, expected_type in (({}, 2), ({'motion': 'cartesian'}, 7), ({'motion': 'joint'}, 2)):
            with self.subTest(settings=settings):
                self.sdk.points.clear()
                self.controller.command(self.client, {
                    'action': 'flow', 'steps': [{'position': 'Target', **settings}],
                })
                self.tick()
                point = self.sdk.points[-1]
                self.assertEqual(point[0], expected_type)
                if expected_type == 7:
                    self.assertGreater(point[2], 0)
                else:
                    self.assertAlmostEqual(point[1], 30.0)
                self.controller.command(self.client, {'action': 'stop'})
                self.tick()

    def test_joint_stop_returns_physical_joystick_to_cartesian_mode(self):
        self.tick()
        self.robot.start('joint')
        self.assertEqual(self.sdk.control_mode, 2)
        self.sdk.calls.clear()
        self.robot.stop()
        self.assertEqual(self.sdk.control_mode, 3)
        self.assertLess(self.sdk.calls.index('StopControlAPI'), self.sdk.calls.index('SetCartesianControl'))

    def test_cartesian_api_motion_also_restores_joint_mode_joystick(self):
        self.tick()
        self.robot.start('cartesian')
        self.assertEqual(self.sdk.control_mode, 3)
        self.sdk.calls.clear()
        self.robot.stop()
        self.assertEqual(self.sdk.physical_mode, 3)
        self.assertLess(self.sdk.calls.index('StopControlAPI'), self.sdk.calls.index('SetCartesianControl'))

    def test_idle_joystick_mode_can_be_restored_explicitly(self):
        self.sdk.control_mode = 1
        self.tick()
        self.assertTrue(self.controller.command(self.client, {'action': 'joystick_cartesian'})['accepted'])
        self.assertEqual(self.sdk.control_mode, 3)
        self.assertEqual(self.controller.state()['status'], 'Ready')
        self.assertEqual(self.controller.state()['error'], '')

    def test_failed_joystick_restore_returns_actionable_error(self):
        self.sdk.control_mode = 1
        self.tick()
        self.sdk.failures['SetCartesianControl'] = 42
        with self.assertRaisesRegex(AppError, 'SetCartesianControl failed: SDK code 42') as error:
            self.controller.command(self.client, {'action': 'joystick_cartesian'})
        self.assertEqual(error.exception.status, 409)
        self.assertIn('SetCartesianControl failed', self.controller.state()['error'])

    def test_joint_target_crossing_angle_limit_is_rejected_before_motion(self):
        self.sdk.joints[3] = 9960.97
        self.tick()
        self.controller.storage.save('positions', 'Boundary', {
            'name': 'Boundary', 'joints': [0.0, 0.0, 0.0, 8249.114, 0.0, 0.0],
            'cartesian': [0.0] * 6, 'gripper': [0.0, 0.0],
            'serial': self.robot.serial, 'model': self.robot.model,
        })
        self.controller.command(self.client, {'action': 'flow', 'steps': [{'position': 'Boundary', 'motion': 'joint'}]})
        self.sdk.calls.clear()
        self.tick()
        self.assertIn('Joint 4 shortest path crosses the observed 10000-degree angle boundary', self.controller.state()['error'])
        self.assertNotIn('StartControlAPI', self.sdk.calls)
        self.assertNotIn('SendAdvanceTrajectory', self.sdk.calls)

    def test_sdk_refusal_is_still_reported_and_cancels_motion(self):
        self.sdk.flags = {'WarningOverchargeForce'}
        self.tick()
        self.sdk.failures['StartControlAPI'] = 42
        self.jog()
        self.tick()
        state = self.controller.state()
        self.assertIn('StartControlAPI failed: SDK code 42', state['error'])
        self.assertFalse(state['busy'])
        self.assertFalse(state['ready'])

    def test_velocity_sdk_refusal_is_not_silenced_by_warning(self):
        self.sdk.flags = {'WarningOverchargeForce'}
        self.robot.start('joint')
        self.sdk.failures['SendBasicTrajectory'] = 42
        with self.assertRaisesRegex(NativeError, 'SendBasicTrajectory failed: SDK code 42'):
            self.robot.send_velocity(joints=[-10.0] + [0.0] * 5)

    def test_stale_and_invalid_feedback_still_reject_control(self):
        self.robot.start('joint')
        self.sdk.now += 1.1
        with self.assertRaisesRegex(NativeError, 'Fresh robot telemetry'):
            self.robot.send_velocity(joints=[0.0] * 6)
        self.sdk.nonfinite = True
        with self.assertRaisesRegex(NativeError, 'nonfinite telemetry'):
            self.robot.read()
        self.robot.previous['time'] = self.sdk.now
        with self.assertRaisesRegex(NativeError, 'invalid telemetry'):
            self.robot.send_velocity(joints=[0.0] * 6)

    def test_stop_release_expiry_and_disconnect_work_during_overload(self):
        self.sdk.flags = {'WarningOverchargeForce'}
        self.tick()
        for action in ('stop', 'jog_release', 'expiry', 'disconnect'):
            with self.subTest(action=action):
                self.jog()
                self.tick()
                if action == 'expiry':
                    self.sdk.now += 0.41
                elif action == 'disconnect':
                    self.controller.disconnect(self.client)
                else:
                    self.controller.command(self.client, {'action': action, 'jog_id': 'jog-1'})
                self.tick()
                self.assertIsNone(self.controller.operation)
                self.assertFalse(self.robot.started)
                if action == 'disconnect':
                    self.controller.register(self.client)

    def test_browser_heartbeat_timeout_stops_motion_during_warning(self):
        self.sdk.flags = {'WarningOverchargeForce'}
        self.tick()
        self.jog()
        self.tick()
        self.controller.operation['expires'] = self.sdk.now + 10
        self.sdk.now += 1.6
        self.tick()
        self.assertIsNone(self.controller.operation)
        self.assertFalse(self.robot.started)
        self.assertEqual(self.controller.message, 'Browser connection lost.')
        self.sdk.flags.clear()
        self.tick()
        self.assertEqual(self.controller.message, 'Browser connection lost.')

    def test_interrupted_sequence_records_step_reason_and_feedback(self):
        self.tick()
        self.controller.storage.save('positions', 'Target', {
            'name': 'Target', 'joints': [30.0] * 6,
            'cartesian': [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            'gripper': [0.0, 0.0], 'serial': self.robot.serial, 'model': self.robot.model,
        })
        self.controller.command(self.client, {'action': 'flow', 'steps': [{'position': 'Target'}]})
        self.tick()
        self.sdk.now += 1.6
        self.tick()
        with open(self.controller.diagnostic_log, encoding='utf-8') as stream:
            record = json.load(stream)
        self.assertEqual(record['event'], 'sequence_interrupted')
        self.assertEqual(record['reason'], 'Browser connection lost.')
        self.assertEqual(record['motion']['step'], 1)
        self.assertEqual(record['motion']['block']['position'], 'Target')
        self.assertEqual(record['snapshot']['serial'], self.robot.serial)
        self.assertFalse(self.robot.started)

    def test_sequence_failure_remains_visible_after_status_refresh(self):
        self.tick()
        self.controller.storage.save('positions', 'Target', {
            'name': 'Target', 'joints': [30.0] * 6,
            'cartesian': [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            'gripper': [0.0, 0.0], 'serial': self.robot.serial, 'model': self.robot.model,
        })
        self.controller.command(self.client, {'action': 'flow', 'steps': [{'position': 'Target', 'motion': 'joint'}]})
        self.tick()
        with patch.object(self.controller, '_native_stream', side_effect=AppError('Arm motion is blocked or its target is unreachable.')):
            self.tick()
        self.tick()
        state = self.controller.state()
        self.assertFalse(state['busy'])
        self.assertEqual(state['status'], 'Error')
        self.assertEqual(state['message'], 'Arm motion is blocked or its target is unreachable.')
        self.assertEqual(state['error'], state['message'])
        with open(state['diagnostic_log'], encoding='utf-8') as stream:
            record = json.load(stream)
        self.assertEqual(record['reason'], state['error'])
        self.assertTrue(record['error'])

    def test_position_servo_keeps_correcting_until_measured_feedback_arrives(self):
        self.tick()
        self.controller.snapshot['cartesian'] = [0.0] * 6
        self.controller.snapshot['cartesian_time'] = self.sdk.now - 0.05
        phase = {
            'block': {'timing': 'speed'}, 'began': self.sdk.now - 1,
            'duration': 1, 'stage': 'arm', 'kind': 'cartesian',
            'last_velocity': {'cartesian': [88.0] + [0.0] * 5},
            'response': 0.025,
        }
        # The predictor has already crossed a target 2.2 mm away, while the
        # measured arm has not moved into the configured 2 mm tolerance.
        correction = self.controller._servo(
            self.controller.snapshot['cartesian'][:3], [0.0] * 3,
            [2.2, 0.0, 0.0], [150.0] * 3, 2.0, phase, self.sdk.now,
        )
        self.assertGreater(correction[0], 0)
        self.assertLess(correction[0], 30)
        self.controller.snapshot['cartesian'][0] = 0.3
        self.controller.snapshot['cartesian_time'] = self.sdk.now + 0.05
        self.sdk.now += 0.05
        arrived = self.controller._servo(
            self.controller.snapshot['cartesian'][:3], [0.0] * 3,
            [2.2, 0.0, 0.0], [150.0] * 3, 2.0, phase, self.sdk.now,
        )
        self.assertEqual(arrived[0], 0.0)

    def test_small_closing_overshoot_is_complete_but_large_miss_is_not(self):
        self.tick()
        self.controller.snapshot['gripper'] = [0.0, 7212.0]
        phase = {
            'block': {
                'target': {'gripper': [0.0, 7170.0]},
                'tolerances': dict(self.controller.defaults), 'speed': 100,
            },
            'start': {'gripper': [0.0, 7000.0]},
            'grip_reference': [0.0, 7212.0],
            'progress': [self.sdk.now] * 2, 'accepted': {},
        }
        motion = {'held': {}}
        self.assertTrue(self.controller._grip_arrived(motion, phase, self.sdk.now))
        self.assertEqual(motion['held'][1], (7170.0, 7212.0))
        self.controller.snapshot['gripper'][1] = 7260.0
        self.assertFalse(self.controller._grip_arrived(motion, phase, self.sdk.now))
        self.assertEqual(motion['held'][1], (7170.0, 7212.0))

    def test_physical_joystick_can_take_control_during_overload(self):
        self.sdk.flags = {'WarningOverchargeForce'}
        self.tick()
        self.jog()
        self.tick()
        self.sdk.joystick = True
        self.sdk.calls.clear()
        self.tick()
        self.tick()
        self.assertIsNone(self.controller.operation)
        self.assertFalse(self.robot.started)
        self.assertNotIn('SetCartesianControl', self.sdk.calls)
        self.assertFalse(self.controller.state()['ready'])
        self.assertEqual(self.controller.status, 'Joystick')
        with self.assertRaises(AppError):
            self.jog()
        with self.assertRaises(JoystickOverride):
            self.robot.start('joint')
        self.sdk.joystick = False
        self.tick()
        self.assertTrue(self.controller.state()['ready'])
        self.jog()
        self.tick()
        self.assertIsNotNone(self.controller.operation)

    def test_web_route_accepts_overload_command_and_exposes_warning(self):
        self.sdk.flags = {'WarningOverchargeForce'}
        self.tick()
        payload = json.dumps({'client': self.client, 'action': 'jog', 'group': 'joint',
                              'axis': 0, 'direction': -1, 'speed': 10, 'jog_id': 'jog-1'}).encode()
        handler = object.__new__(Handler)
        handler.server = SimpleNamespace(controller=self.controller, server_address=('127.0.0.1', 8765))
        handler.path = '/api/motion'
        handler.headers = {'Host': '127.0.0.1:8765', 'Content-Length': str(len(payload)),
                           'X-Control-Token': self.token}
        handler.rfile = io.BytesIO(payload)
        handler._send = Mock()
        handler.do_POST()
        handler._send.assert_called_once_with(200, {'accepted': True})
        self.tick()
        self.assertLess(self.sdk.points[-1][1], 0)
        handler._send.reset_mock()
        handler.path = '/api/state'
        handler.do_GET()
        status, state = handler._send.call_args.args
        self.assertEqual(status, 200)
        self.assertTrue(state['ready'])
        self.assertTrue(state['busy'])
        self.assertEqual(state['warning'], 'Arm overload')
        self.assertTrue(state['snapshot']['fault'])


if __name__ == '__main__':
    unittest.main()
