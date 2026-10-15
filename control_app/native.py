import ctypes
import fcntl
import json
import math
import os
import time
from pathlib import Path

from .sdk_types import AngularPosition, CartesianPosition, ClientConfigurations, ControlMappingCharts, GeneralInformations, Gripper, JoystickCommand, KinovaDevice, QuickStatus, RobotIdentity, SystemError, TrajectoryFIFO, TrajectoryPoint


CART_NAMES = ('X', 'Y', 'Z', 'ThetaX', 'ThetaY', 'ThetaZ')
STICK_NAMES = ('InclineLeftRight', 'InclineForwardBackward', 'Rotate', 'MoveLeftRight', 'MoveForwardBackward', 'PushPull')
BUTTON_EVENTS = ('OneClick', 'TwoClick', 'HoldOneSec', 'HoldTwoSec', 'HoldThreeSec', 'HoldFourSec', 'HoldDown')
ABSENT_CONTROLLER_CODES = {1009, 1013, 1015, 1021, 2100}
ARM_JOINT_COUNTS = {0: 6, 1: 6, 2: 4, 3: 6, 5: 6, 6: 6, 7: 6, 8: 7}
ERROR_TYPES = ('ERROR_NOTINITIALIZED', 'keos_err1', 'keos_err2', 'keos_err3', 'User_err_start_marker', 'errorlog_Actuator_Temperature', 'errorlog_Actuator_TemperatureOK', 'errorlog_Finger_Temperature', 'errorlog_Finger_TemperatureOK', 'errorlog_voltage', 'errorlog_voltageOK', 'errorlog_current_FingersClosing', 'errorlog_current_FingersOpening', 'errorlog_current_FingersOK', 'errorlog_current_Actuators', 'errorlog_current_ActuatorsOK', 'errorLog_RobotStatus_Build_Incomplete', 'errorLogger_END')


class NativeError(RuntimeError):
    pass


class JoystickOverride(NativeError):
    pass


def vector(values, length, label):
    if not isinstance(values, (list, tuple)) or len(values) != length:
        raise NativeError('%s requires %d values.' % (label, length))
    result = []
    for value in values:
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise NativeError('%s requires finite numbers.' % label)
        result.append(float(value))
    return result


def finite_structure(value):
    if isinstance(value, ctypes.Structure):
        return all(finite_structure(getattr(value, name)) for name, *_ in value._fields_)
    if isinstance(value, ctypes.Array):
        return all(finite_structure(item) for item in value)
    return not isinstance(value, float) or math.isfinite(value)


def text_value(value):
    return bytes(value).split(b'\0', 1)[0].decode('ascii', errors='replace').strip()


def identity_text(value, serial=False):
    try:
        result = bytes(value).split(b'\0', 1)[0].decode('ascii').strip(' ')
    except UnicodeDecodeError:
        return ''
    if not result or any(ord(character) < 32 or ord(character) > 126 for character in result):
        return ''
    if serial and any(character.isspace() for character in result):
        return ''
    return result if any(character.isalnum() for character in result) else ''


def angle_difference(value, previous):
    return (value - previous + 180.0) % 360.0 - 180.0


class NativeRobot:
    def __init__(self, library=None, serial=None, joint_limits=None, preset_positions=None):
        self.library = str(library or Path(__file__).resolve().parent.parent / 'kinova-sdk' / 'API' / 'Kinova.API.USBCommandLayerUbuntu.so')
        self.requested_serial = serial
        self.requested_joint_limits = joint_limits
        self.requested_presets = preset_positions
        self.serial = ''
        self.model = ''
        self.identity_verified = False
        self.identity_source = ''
        self.identity_aliases = ()
        self.code_version = 0
        self.firmware = ''
        self.preset_source = ''
        self.joint_count = 6
        self.limits = {'joint': [36.0, 36.0, 36.0, 48.0, 48.0, 48.0], 'cartesian': [200.0] * 3 + [30.0] * 3, 'gripper': [10800.0, 10800.0]}
        self.speed_source = 'Manual control limits: Gen2 joint and gripper manual; Cartesian limits awaiting robot. Maximum-speed joint sequences: firmware trajectory defaults.'
        self.connected = False
        self.initialized = False
        self.started = False
        self.previous = None
        self.functions = {}
        self._lock = None
        self._libraries = []
        self._kind = 'joint'
        self._frame = 0
        self._preset = None
        self._preset_control = False
        self._preset_mapping = None
        self._preset_mapping_error = None
        self._presets = {}
        self._preset_error = None
        self._telemetry_fault = False
        self._joystick_available = False
        self._joint_position_time = None
        self._cartesian_position_time = None
        self._raw_finger_limits = [10800.0] * 3
        self._inventory_count = None
        self._limit_snapshot_configured = False
        self._specific_unreliable = False
        self._general_precheck = None
        self._api_observed = False
        self._flash_error_log_enabled = None
        self.joystick_source = 'Awaiting physical joystick telemetry'

    @property
    def kind(self):
        return 'preset' if self._preset_control else self._kind

    def _load(self):
        if ctypes.sizeof(ctypes.c_void_p) != 8:
            raise NativeError('The Kinova amd64 SDK requires 64-bit Python.')
        sizes = {TrajectoryPoint: 120, GeneralInformations: 920, ClientConfigurations: 2480, Gripper: 380, SystemError: 236, QuickStatus: 14}
        if any(ctypes.sizeof(kind) != expected for kind, expected in sizes.items()):
            raise NativeError('Unsupported Kinova SDK structure layout.')
        comm = Path(self.library).resolve().parent / 'Kinova.API.CommLayerUbuntu.so'
        try:
            if comm.is_file():
                self._libraries.append(ctypes.CDLL(str(comm), mode=ctypes.RTLD_GLOBAL))
            lib = ctypes.CDLL(self.library, mode=ctypes.RTLD_GLOBAL)
        except OSError as error:
            raise NativeError('Cannot load the Kinova USB SDK: %s' % error) from error
        self._libraries.append(lib)
        pointer = ctypes.POINTER
        signatures = {
            'InitAPI': [], 'CloseAPI': [], 'StartControlAPI': [], 'StopControlAPI': [],
            'SetAngularControl': [], 'SetCartesianControl': [], 'EraseAllTrajectories': [],
            'SetFrameType': [ctypes.c_int],
            'GetDevices': [pointer(KinovaDevice), pointer(ctypes.c_int)], 'SetActiveDevice': [KinovaDevice],
            'GetAngularPosition': [pointer(AngularPosition)], 'GetAngularVelocity': [pointer(AngularPosition)],
            'GetCartesianPosition': [pointer(CartesianPosition)], 'GetQuickStatus': [pointer(QuickStatus)],
            'GetGeneralInformations': [pointer(GeneralInformations)], 'GetGlobalTrajectoryInfo': [pointer(TrajectoryFIFO)],
            'GetClientConfigurations': [pointer(ClientConfigurations)], 'GetGripperStatus': [pointer(Gripper)],
            'GetRobotIdentity': [pointer(RobotIdentity)],
            'GetSystemErrorCount': [pointer(ctypes.c_uint)], 'GetSystemError': [ctypes.c_uint, pointer(SystemError)],
            'GetJoystickValueSpecific': [ctypes.c_int, pointer(JoystickCommand)],
            'GetControlMapping': [pointer(ControlMappingCharts)], 'SendJoystickCommand': [JoystickCommand],
            'SendBasicTrajectory': [TrajectoryPoint], 'SendAdvanceTrajectory': [TrajectoryPoint]
        }
        optional = {'GetGripperStatus', 'GetControlMapping', 'GetRobotIdentity', 'GetJoystickValueSpecific', 'GetSystemErrorCount', 'GetSystemError'}
        for name, arguments in signatures.items():
            try:
                function = getattr(lib, name)
            except AttributeError as error:
                if name in optional:
                    continue
                raise NativeError('The Kinova SDK does not export %s.' % name) from error
            function.argtypes = arguments
            function.restype = ctypes.c_int
            self.functions[name] = function

    def _call(self, name, *arguments):
        if name not in self.functions:
            raise NativeError('The Kinova SDK does not export %s.' % name)
        result = self.functions[name](*arguments)
        if result != 1:
            raise NativeError('%s failed: SDK code %s.' % (name, result))
        return result

    def _claim(self):
        lock_path = '/tmp/kinova-usb-%d.lock' % os.getuid()
        flags = os.O_CREAT | os.O_RDWR | os.O_CLOEXEC | getattr(os, 'O_NOFOLLOW', 0)
        descriptor = os.open(lock_path, flags, 0o600)
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as error:
            os.close(descriptor)
            raise NativeError('Another program owns the Kinova USB connection.') from error
        self._lock = descriptor

    def _release(self):
        if self._lock is not None:
            descriptor, self._lock = self._lock, None
            try:
                fcntl.flock(descriptor, fcntl.LOCK_UN)
            finally:
                os.close(descriptor)

    def connect(self):
        if self.connected:
            return self.previous
        self._claim()
        try:
            if not self.functions:
                self._load()
            self.initialized = True
            self._call('InitAPI')
            devices = (KinovaDevice * 20)()
            result = ctypes.c_int()
            count = self.functions['GetDevices'](devices, ctypes.byref(result))
            if result.value != 1 or not 1 <= count <= 20:
                raise NativeError('No Kinova robot is available over USB.')
            if self.requested_serial and (not isinstance(self.requested_serial, str) or identity_text(self.requested_serial.encode('ascii', errors='replace'), True) != self.requested_serial):
                raise NativeError('The requested robot serial is invalid.')
            matches = list(devices[:count]) if count == 1 else [device for device in devices[:count] if self.requested_serial and identity_text(device.SerialNumber, True) == self.requested_serial]
            if len(matches) != 1:
                raise NativeError('Select one connected Kinova robot using its serial number.')
            device = matches[0]
            self._call('SetActiveDevice', device)
            general = GeneralInformations()
            configuration = ClientConfigurations()
            self._call('GetGeneralInformations', ctypes.byref(general))
            self._call('GetClientConfigurations', ctypes.byref(configuration))
            if not finite_structure(general) or not finite_structure(configuration):
                raise NativeError('The robot returned invalid configuration telemetry.')
            self._resolve_identity(configuration)
            self._flash_error_log_enabled = bool(configuration.EnableFlashErrorLog)
            if self.requested_serial and self.requested_serial not in self.identity_aliases:
                raise NativeError('The selected robot does not match the requested serial.')
            robot_type = int(device.DeviceType)
            if robot_type not in ARM_JOINT_COUNTS and 'GetRobotIdentity' in self.functions:
                identity = RobotIdentity()
                self._call('GetRobotIdentity', ctypes.byref(identity))
                robot_type = int(identity.RobotType)
            if robot_type not in ARM_JOINT_COUNTS:
                raise NativeError('The connected Kinova robot type is unsupported.')
            count = ARM_JOINT_COUNTS[robot_type]
            self._inventory_count = int(general.ConnectedActuatorCount)
            if self._inventory_count < count:
                raise NativeError('The robot did not report all arm actuators.')
            self.joint_count = count
            self.code_version = int(general.CodeVersion)
            self.firmware = '%d.%d.%d' % ((self.code_version >> 16) & 255, (self.code_version >> 8) & 255, self.code_version & 255) if 0 < self.code_version <= 0xffffff else ''
            split = 4 if count == 7 else min(3, count)
            manual_limits = [36.0] * split + [48.0] * (count - split)
            if self.requested_joint_limits is not None:
                selected = vector(self.requested_joint_limits, count, 'Joint speed limits')
                if any(value <= 0 or value > cap for value, cap in zip(selected, manual_limits)):
                    raise NativeError('Joint speed limits must be positive and within Gen2 manual limits.')
                self.limits['joint'] = selected
            else:
                self.limits['joint'] = manual_limits
            translation = float(configuration.MaxTranslationVelocity) * 1000.0
            orientation = math.degrees(float(configuration.MaxOrientationVelocity))
            if translation <= 0 or orientation <= 0:
                raise NativeError('The robot did not report positive Cartesian speed limits.')
            self.limits['cartesian'] = [translation] * 3 + [orientation] * 3
            self._frame = int(configuration.FrameType)
            if self._frame not in (0, 1):
                raise NativeError('The robot reported an invalid Cartesian frame.')
            self._raw_finger_limits = [10800.0] * 3
            finger_source = 'Gen2 manual'
            if 'GetGripperStatus' in self.functions:
                gripper = Gripper()
                code = self.functions['GetGripperStatus'](ctypes.byref(gripper))
                if code == 1 and finite_structure(gripper):
                    valid = [finger.IsFingerConnected == 1 and finger.IsFingerInit == 1 and 0 < finger.MaxSpeed <= 10800.0 for finger in gripper.Fingers]
                    for index, finger in enumerate(gripper.Fingers):
                        if valid[index]:
                            self._raw_finger_limits[index] = float(finger.MaxSpeed)
                    if all(valid):
                        finger_source = 'robot metadata capped by Gen2 manual'
                    elif any(valid):
                        finger_source = 'robot metadata with Gen2 manual fallback'
            self.limits['gripper'] = [min(self._raw_finger_limits[:2]), self._raw_finger_limits[2]]
            joint_source = 'application caps within Gen2 manual limits' if self.requested_joint_limits is not None else 'Gen2 manual; the SDK has no joint limit getter'
            native_source = 'firmware trajectory defaults; explicit joint caps retained' if self.requested_joint_limits is not None else 'firmware trajectory defaults'
            self.speed_source = 'Manual control limits: joint %s; Cartesian robot configuration; gripper %s. Maximum-speed joint sequences: %s; Cartesian sequences: robot configuration limits.' % (joint_source, finger_source, native_source)
            self._presets = {}
            self.preset_source = ''
            self._preset_error = None
            try:
                self._load_presets(configuration)
            except NativeError as error:
                self._preset_error = str(error)
            self.connected = True
            self.previous = None
            self._limit_snapshot_configured = False
            return self.read()
        except BaseException:
            try:
                self.close()
            except Exception:
                self._release()
            raise

    def _resolve_identity(self, configuration):
        serial = identity_text(configuration.Serial, True)
        model = identity_text(configuration.Model)
        verification = ClientConfigurations()
        self._call('GetClientConfigurations', ctypes.byref(verification))
        if not finite_structure(verification):
            raise NativeError('The robot returned invalid identity telemetry.')
        verified_serial = identity_text(verification.Serial, True)
        verified_model = identity_text(verification.Model)
        if serial and verified_serial and serial != verified_serial or model and verified_model and model != verified_model:
            raise NativeError('Robot identity changed during verification.')
        if serial and model:
            if serial != verified_serial or model != verified_model:
                raise NativeError('The robot identity could not be verified.')
            source = 'Verified live robot configuration'
        elif verified_serial and verified_model:
            serial, model = verified_serial, verified_model
            confirmation = ClientConfigurations()
            self._call('GetClientConfigurations', ctypes.byref(confirmation))
            if not finite_structure(confirmation) or identity_text(confirmation.Serial, True) != serial or identity_text(confirmation.Model) != model:
                raise NativeError('The robot identity could not be verified.')
            source = 'Verified live robot configuration'
        elif 'GetRobotIdentity' in self.functions:
            identity, confirmation = RobotIdentity(), RobotIdentity()
            self._call('GetRobotIdentity', ctypes.byref(identity))
            self._call('GetRobotIdentity', ctypes.byref(confirmation))
            candidate_serial, candidate_model = identity_text(identity.SerialNumber, True), identity_text(identity.Model)
            if not candidate_serial or not candidate_model or identity_text(confirmation.SerialNumber, True) != candidate_serial or identity_text(confirmation.Model) != candidate_model:
                raise NativeError('The robot identity could not be verified.')
            if any(value and value != candidate_serial for value in (serial, verified_serial)) or any(value and value != candidate_model for value in (model, verified_model)):
                raise NativeError('Robot identity sources disagree.')
            serial, model = candidate_serial, candidate_model
            source = 'Verified live robot identity'
        else:
            raise NativeError('The robot identity could not be verified.')
        self.serial, self.model = serial, model
        self.identity_aliases = (serial,)
        self.identity_source = source
        self.identity_verified = True

    def _valid_joystick(self, command):
        axes = [float(getattr(command, name)) for name in STICK_NAMES]
        return all(value in (0, 1) for value in command.ButtonValue) and all(math.isfinite(value) and abs(value) <= 1.00001 for value in axes)

    def _joystick_active(self, command):
        return bool(any(command.ButtonValue) or any(abs(float(getattr(command, name))) > 0.05 for name in STICK_NAMES))

    def _physical_joystick(self):
        active = False
        available = False
        self._general_precheck = None
        if 'GetJoystickValueSpecific' in self.functions and not self._specific_unreliable:
            for controller in (0, 1):
                command = JoystickCommand()
                result = self.functions['GetJoystickValueSpecific'](controller, ctypes.byref(command))
                if result != 1:
                    if result in ABSENT_CONTROLLER_CODES:
                        continue
                    raise NativeError('Physical joystick telemetry failed: SDK code %s.' % result)
                if not self._valid_joystick(command):
                    self._specific_unreliable = True
                    break
                available = True
                active = active or self._joystick_active(command)
        if self._specific_unreliable or not available:
            general = GeneralInformations()
            self._call('GetGeneralInformations', ctypes.byref(general))
            if not finite_structure(general):
                self._telemetry_fault = True
                raise NativeError('The robot returned nonfinite controller telemetry.')
            if self._inventory_count is not None and general.ConnectedActuatorCount != self._inventory_count:
                self._telemetry_fault = True
                raise NativeError('The connected actuator inventory changed.')
            controller = int(general.Controller)
            command = general.ActualJoystickCommand
            if controller in (0, 1) and not self._valid_joystick(command):
                raise NativeError('The active physical controller returned invalid telemetry.')
            active = controller in (0, 1) and (self._joystick_active(command) or self.started and self._api_observed)
            if controller == 2 and self.started:
                self._api_observed = True
            available = controller in range(8)
            self._general_precheck = general
            self.joystick_source = 'Controller ownership and validated physical-owner joystick telemetry; controller-specific getter unsupported'
        else:
            self.joystick_source = 'Controller-specific physical joystick telemetry'
        self._joystick_available = available
        if active and self.started:
            self.stop(handover=True)
            raise JoystickOverride('Physical joystick control is active.')
        return bool(active)

    def read(self, refresh=None):
        if not self.connected:
            raise NativeError('The Kinova robot is disconnected.')
        joystick = self._physical_joystick()
        quick = QuickStatus()
        general = self._general_precheck if self._general_precheck is not None else GeneralInformations()
        angular, velocity = AngularPosition(), AngularPosition()
        cartesian, fifo = CartesianPosition(), TrajectoryFIFO()
        targets = [('GetQuickStatus', quick), ('GetGeneralInformations', general), ('GetAngularVelocity', velocity), ('GetGlobalTrajectoryInfo', fifo), ('GetCartesianPosition', cartesian), ('GetAngularPosition', angular)]
        self._telemetry_fault = False
        if self._general_precheck is not None:
            targets = [(name, target) for name, target in targets if name != 'GetGeneralInformations']
        joint_time = cartesian_time = fifo_time = None
        for name, target in targets:
            if refresh is not None and name != 'GetQuickStatus' and not self._telemetry_fault and not joystick:
                refresh()
            self._call(name, ctypes.byref(target))
            if not finite_structure(target):
                self._telemetry_fault = True
                raise NativeError('The robot returned nonfinite telemetry.')
            if name == 'GetQuickStatus':
                if quick.ControlFrameType not in (0, 1):
                    self._telemetry_fault = True
                    raise NativeError('The robot reported an invalid Cartesian frame.')
            elif name == 'GetGeneralInformations':
                if general.ConnectedActuatorCount != self._inventory_count:
                    self._telemetry_fault = True
                    raise NativeError('The connected actuator inventory changed.')
            elif name == 'GetGlobalTrajectoryInfo':
                fifo_time = time.monotonic()
            elif name == 'GetCartesianPosition':
                cartesian_time = time.monotonic()
            elif name == 'GetAngularPosition':
                joint_time = time.monotonic()
        joints = [float(getattr(angular.Actuators, 'Actuator%d' % index)) for index in range(1, self.joint_count + 1)]
        joint_velocity_sdk = [float(getattr(velocity.Actuators, 'Actuator%d' % index)) for index in range(1, self.joint_count + 1)]
        pose = [float(getattr(cartesian.Coordinates, name)) * 1000.0 if index < 3 else math.degrees(float(getattr(cartesian.Coordinates, name))) for index, name in enumerate(CART_NAMES)]
        fingers = [float(getattr(angular.Fingers, 'Finger%d' % index)) for index in range(1, 4)]
        joint_velocity = [0.0] * self.joint_count
        cartesian_velocity, finger_velocity = [0.0] * 6, [0.0] * 3
        if self.previous is not None:
            joint_dt = joint_time - self._joint_position_time
            cartesian_dt = cartesian_time - self._cartesian_position_time
            if joint_dt > 0:
                joint_velocity = [angle_difference(value, old) / joint_dt for value, old in zip(joints, self.previous['joints'])]
                finger_velocity = [(value - old) / joint_dt for value, old in zip(fingers, self.previous['fingers_raw'])]
            if cartesian_dt > 0:
                cartesian_velocity = [(value - old if index < 3 else angle_difference(value, old)) / cartesian_dt for index, (value, old) in enumerate(zip(pose, self.previous['cartesian']))]
        status = general.ActualSystemStatus
        reasons = [label for flag, label in ((status.MajorErrorOccured, 'Major robot error'), (status.WarningLowVoltage, 'Low voltage'), (status.WarningOverchargeForce, 'Arm overload'), (status.WarningOverchargeFingers, 'Gripper overload'), (quick.CartesianFaultState, 'Cartesian controller fault')) if flag]
        ready = [getattr(quick, 'Finger%dStatus' % index) == 1 for index in range(1, 4)]
        native_limits = {'context': 'joint' if quick.ControlActiveModule in (1, 2) else 'cartesian' if quick.ControlActiveModule in (3, 4) else 'other', 'group_speeds': [float(general.ActualLimitations.speedParameter1), float(general.ActualLimitations.speedParameter2)], 'gripper_speed': float(general.ActualLimitations.speedParameter3)}
        if not self._limit_snapshot_configured:
            self._limit_snapshot_configured = True
            if native_limits['context'] == 'joint' and all(value > 0 for value in native_limits['group_speeds']):
                split = 4 if self.joint_count == 7 else min(3, self.joint_count)
                context_caps = [native_limits['group_speeds'][0]] * split + [native_limits['group_speeds'][1]] * (self.joint_count - split)
                self.limits['joint'] = [min(value, cap) for value, cap in zip(self.limits['joint'], context_caps)]
                self.speed_source += ' Initial angular group limits were read and capped by the manual limits.'
        snapshot = {
            'time': time.monotonic(), 'joints_time': joint_time, 'cartesian_time': cartesian_time, 'fifo_time': fifo_time,
            'joints': joints, 'joint_velocity': joint_velocity,
            'joint_velocity_sdk': joint_velocity_sdk, 'cartesian': pose, 'cartesian_velocity': cartesian_velocity,
            'gripper': [(fingers[0] + fingers[1]) / 2.0, fingers[2]],
            'gripper_velocity': [(finger_velocity[0] + finger_velocity[1]) / 2.0, finger_velocity[2]],
            'fingers_raw': fingers, 'fingers_velocity_raw': finger_velocity,
            'fingers_ready': ready, 'gripper_ready': [all(ready[:2]), ready[2]],
            'fault': bool(reasons), 'fault_reasons': reasons, 'joystick': joystick,
            'joystick_available': self._joystick_available, 'joystick_source': self.joystick_source, 'frame': int(quick.ControlFrameType),
            'retract_type': int(quick.RetractType), 'controller': int(general.Controller),
            'serial': self.serial, 'model': self.model, 'identity_verified': self.identity_verified,
            'identity_source': self.identity_source, 'identity_aliases': list(self.identity_aliases),
            'firmware': self.firmware, 'code_version': self.code_version, 'preset_source': self.preset_source,
            'presets_available': sorted(self._presets),
            'fifo': int(fifo.TrajectoryCount),
            'voltage': float(general.SupplyVoltage), 'temperatures': list(general.ActuatorsTemperatures)[:self.joint_count],
            'finger_temperatures': list(general.FingersTemperatures), 'comm_errors': list(general.ActuatorsCommErrors)[:self.joint_count],
            'finger_comm_errors': list(general.FingersCommErrors), 'api_enabled': quick.ControlEnableStatus == 0,
            'quick_status': {name: int(getattr(quick, name)) for name, *_ in quick._fields_},
            'system_status': {name: int(getattr(status, name)) for name, *_ in status._fields_},
            'communication': {name: int(getattr(general, name)) for name in ('ErrorsMainSPICount', 'ErrorsExternalSPICount', 'ErrorsMainCANCount', 'ErrorsExternalCANCount')},
            'current': float(general.TotalCurrent), 'power': float(general.Power), 'startup_time': float(general.TimeFromStartup),
            'flash_error_log_enabled': self._flash_error_log_enabled,
            'native_limits': native_limits, 'actuator_inventory_count': self._inventory_count
        }
        for name in ('joints', 'joint_velocity', 'joint_velocity_sdk', 'cartesian', 'cartesian_velocity', 'gripper', 'gripper_velocity', 'fingers_raw', 'fingers_velocity_raw'):
            if not all(math.isfinite(value) for value in snapshot[name]):
                self._telemetry_fault = True
                raise NativeError('The robot returned nonfinite telemetry.')
        self.previous = snapshot
        self._frame = snapshot['frame']
        self._joint_position_time, self._cartesian_position_time = joint_time, cartesian_time
        return snapshot

    def _ready(self, require_started=True):
        if not self.connected or require_started and not self.started:
            raise NativeError('Kinova API control is not active.')
        if self.previous is None or time.monotonic() - self.previous['time'] > 1.0:
            raise NativeError('Fresh robot telemetry is required.')
        # Robot status flags are diagnostic. The SDK decides whether a command
        # is executable; only invalid feedback prevents us from forming it.
        if self._telemetry_fault:
            raise NativeError('The robot returned invalid telemetry.')
        if self.previous['joystick']:
            raise JoystickOverride('Physical joystick control is active.')

    def start(self, kind):
        if kind not in ('joint', 'cartesian', 'gripper'):
            raise NativeError('Unknown robot control mode.')
        self.read()
        self._ready(False)
        if not self._joystick_available:
            raise NativeError('Physical joystick telemetry is unavailable.')
        try:
            self._call('StartControlAPI')
            self.started = True
            self._call('EraseAllTrajectories')
            self._call('SetCartesianControl' if kind == 'cartesian' else 'SetAngularControl')
            self._kind = kind
            self._preset = None
            self._preset_control = False
            self._api_observed = False
            self.read()
            self._ready()
        except Exception:
            try:
                self.stop()
            except NativeError:
                pass
            raise

    def _gripper_values(self, gripper, position=False):
        if gripper is None:
            return None
        if isinstance(gripper, dict):
            if 'raw' in gripper:
                raw = vector(gripper['raw'], 3, 'Physical gripper command')
                limits = self._raw_finger_limits
            else:
                values = vector(gripper.get('values'), 2, 'Gripper command')
                raw = [values[0], values[0], values[1]]
                limits = [self.limits['gripper'][0]] * 2 + [self.limits['gripper'][1]]
        else:
            values = vector(gripper, 2, 'Gripper command')
            raw = [values[0], values[0], values[1]]
            limits = [self.limits['gripper'][0]] * 2 + [self.limits['gripper'][1]]
        if not position and any(abs(value) > cap + 1e-7 for value, cap in zip(raw, limits)):
            raise NativeError('Gripper velocity exceeds its speed limit.')
        return raw

    def send_velocity(self, joints=None, cartesian=None, gripper=None):
        self._ready()
        if joints is not None and cartesian is not None:
            raise NativeError('Use one arm coordinate system per command.')
        joint_values = vector(joints, self.joint_count, 'Joint velocity') if joints is not None else None
        cartesian_values = vector(cartesian, 6, 'Cartesian velocity') if cartesian is not None else None
        finger_values = self._gripper_values(gripper)
        if joint_values is not None and any(abs(value) > cap + 1e-7 for value, cap in zip(joint_values, self.limits['joint'])):
            raise NativeError('Joint velocity exceeds its speed limit.')
        if cartesian_values is not None and any(abs(value) > cap + 1e-7 for value, cap in zip(cartesian_values, self.limits['cartesian'])):
            raise NativeError('Cartesian velocity exceeds its speed limit.')
        use_cartesian = cartesian_values is not None or joints is None and self._kind == 'cartesian'
        if use_cartesian != (self._kind == 'cartesian'):
            raise NativeError('The command does not match the active coordinate system.')
        point = TrajectoryPoint()
        point.Position.Type = 7 if use_cartesian else 8
        point.Position.HandMode = 2 if finger_values is not None else 0
        if use_cartesian:
            for index, (name, value) in enumerate(zip(CART_NAMES, cartesian_values or [0.0] * 6)):
                setattr(point.Position.CartesianPosition, name, value / 1000.0 if index < 3 else math.radians(value))
        else:
            for index, value in enumerate(joint_values or [0.0] * self.joint_count, 1):
                setattr(point.Position.Actuators, 'Actuator%d' % index, value)
        if finger_values is not None:
            if any(value and not self.previous['fingers_ready'][index] for index, value in enumerate(finger_values)):
                raise NativeError('The selected gripper channel is not initialized.')
            for index, value in enumerate(finger_values, 1):
                setattr(point.Position.Fingers, 'Finger%d' % index, value)
        if not finite_structure(point):
            raise NativeError('The velocity command cannot be represented by the Kinova SDK.')
        self._preset_control = False
        self._call('SendBasicTrajectory', point)

    def send_position(self, kind, values, speeds=None, gripper=None):
        self._ready()
        if kind not in ('joint', 'cartesian', 'gripper'):
            raise NativeError('Unknown robot control mode.')
        length = 2 if kind == 'gripper' else self.joint_count if kind == 'joint' else 6
        values = vector(values, length, 'Target position')
        caps = self.limits[kind]
        if speeds is None and kind == 'joint' and self.requested_joint_limits is not None:
            speeds = list(self.limits['joint'])
        if speeds is not None:
            speeds = vector([speeds] * length if isinstance(speeds, (int, float)) and not isinstance(speeds, bool) else speeds, length, 'Target speeds')
            if any(value <= 0 or value > cap + 1e-7 for value, cap in zip(speeds, caps)):
                raise NativeError('Target speeds must be positive and within speed limits.')
        if (kind == 'cartesian') != (self._kind == 'cartesian'):
            raise NativeError('The target does not match the active coordinate system.')
        finger_target = values if kind == 'gripper' and gripper is None else gripper
        finger_values = self._gripper_values(finger_target, True)
        finger_speeds = gripper.get('speeds') if isinstance(gripper, dict) else None
        if kind == 'gripper':
            finger_speeds = speeds
        if finger_speeds is not None:
            rates = vector(finger_speeds, 2, 'Gripper target speeds')
            if any(abs(value - cap) > 1e-5 for value, cap in zip(rates, self.limits['gripper'])):
                raise NativeError('Native gripper position trajectories require maximum speed; use velocity control for adjustable speed.')
        point = TrajectoryPoint()
        point.Position.Type = 1 if kind == 'cartesian' else 2
        point.Position.HandMode = 1 if finger_values is not None else 0
        point.LimitationsActive = int(speeds is not None)
        if kind == 'cartesian':
            for index, (name, value) in enumerate(zip(CART_NAMES, values)):
                setattr(point.Position.CartesianPosition, name, value / 1000.0 if index < 3 else math.radians(value))
            if speeds is not None:
                point.Limitations.speedParameter1 = min(speeds[:3]) / 1000.0
                point.Limitations.speedParameter2 = math.radians(min(speeds[3:]))
        else:
            joint_values = self.previous['joints'] if kind == 'gripper' else values
            for index, value in enumerate(joint_values, 1):
                setattr(point.Position.Actuators, 'Actuator%d' % index, value)
            if speeds is not None:
                joint_rates = self.limits['joint'] if kind == 'gripper' else speeds
                split = 4 if self.joint_count == 7 else min(3, self.joint_count)
                point.Limitations.speedParameter1 = min(joint_rates[:split])
                point.Limitations.speedParameter2 = min(joint_rates[split:])
        if finger_values is not None:
            if not all(self.previous['fingers_ready']):
                raise NativeError('The gripper is not initialized.')
            for index, value in enumerate(finger_values, 1):
                setattr(point.Position.Fingers, 'Finger%d' % index, value)
        if not finite_structure(point):
            raise NativeError('The target cannot be represented by the Kinova SDK.')
        self._preset_control = False
        self._call('SendAdvanceTrajectory', point)

    def set_frame(self, frame):
        if isinstance(frame, bool) or not isinstance(frame, int) or frame not in (0, 1):
            raise NativeError('Cartesian frame must be 0 or 1.')
        if self.started:
            raise NativeError('Stop motion before changing the Cartesian frame.')
        self.read()
        self._ready(False)
        self._call('SetFrameType', frame)
        self._frame = frame

    def _load_presets(self, configuration):
        profiles = self.requested_presets
        if profiles is None:
            try:
                document = json.loads(Path(__file__).with_name('robot_profiles.json').read_text(encoding='utf-8'))
            except (OSError, ValueError) as error:
                raise NativeError('Verified Home and Retract calibration is unavailable.') from error
            if not isinstance(document, dict) or document.get('schema_version') != 1 or not isinstance(document.get('profiles'), list):
                raise NativeError('The robot calibration file is invalid.')
            profiles = document['profiles']
        elif isinstance(profiles, dict):
            profiles = [profiles]
        if not isinstance(profiles, list):
            raise NativeError('The robot calibration is invalid.')
        matches = [profile for profile in profiles if isinstance(profile, dict) and profile.get('serial') == self.serial]
        if len(matches) != 1:
            raise NativeError('Verified Home and Retract calibration is unavailable for this robot.')
        profile = matches[0]
        if not self.identity_verified or profile.get('model') != self.model or profile.get('joint_count') != self.joint_count or not self.firmware or profile.get('firmware') != self.firmware:
            raise NativeError('Home and Retract calibration does not match the verified robot and firmware.')
        signature = profile.get('configuration')
        names = ('Laterality', 'ComplexRetractActive', 'RetractedPositionAngle', 'RetractedPositionCount', 'RobotConfigSelect')
        if not isinstance(signature, dict) or set(signature) != set(names) or any(isinstance(signature[name], bool) or not isinstance(signature[name], (int, float)) or not math.isfinite(signature[name]) or abs(signature[name] - getattr(configuration, name)) > 0.0001 for name in names):
            raise NativeError('Home and Retract calibration does not match the robot retract configuration.')
        source = profile.get('source')
        positions = profile.get('positions')
        if not isinstance(source, str) or not source.strip() or not isinstance(positions, dict):
            raise NativeError('The robot calibration provenance is invalid.')
        verified = {}
        for name, expected in (('home', 1), ('retract', 3)):
            pose = positions.get(name)
            if not isinstance(pose, dict) or pose.get('expected_retract_type') != expected or not isinstance(pose.get('source_files'), list) or len(pose['source_files']) < 2 or not all(isinstance(path, str) and path for path in pose['source_files']):
                raise NativeError('The %s calibration provenance is invalid.' % name.capitalize())
            joints = vector(pose.get('joints_deg'), self.joint_count, 'Calibrated joint position')
            tolerances = vector(pose.get('tolerance_deg'), self.joint_count, 'Calibrated joint tolerance')
            if any(value <= 0 or value > 5 for value in tolerances):
                raise NativeError('Calibrated joint tolerances must be positive and at most 5 degrees.')
            verified[name] = {'joints': joints, 'tolerances': tolerances}
        self._presets = verified
        self.preset_source = source

    def _virtual_button(self, index=None):
        command = JoystickCommand()
        if index is not None:
            command.ButtonValue[index] = 1
        self._call('SendJoystickCommand', command)

    def clear_trajectories(self):
        self._ready()
        if self._physical_joystick():
            raise JoystickOverride('Physical joystick control is active.')
        self._call('EraseAllTrajectories')
        point = TrajectoryPoint()
        point.Position.Type = 7 if self._kind == 'cartesian' else 8
        point.Position.HandMode = 2
        self._call('SendBasicTrajectory', point)
        self._preset = None
        self._preset_control = False

    def preset_tick(self, name, snapshot, token=None):
        if name not in ('home', 'retract'):
            raise NativeError('Unknown native preset.')
        if name not in self._presets:
            raise NativeError(self._preset_error or 'Verified Home and Retract calibration is unavailable.')
        if self._preset is None or self._preset['name'] != name or self._preset['token'] != token or not self._preset_control:
            if self.started:
                self.clear_trajectories()
                self.read()
                self._ready()
                self._call('SetAngularControl')
                self._kind = 'joint'
                self.read()
            else:
                self.start('joint')
            self._ready()
            pose = self._presets[name]
            joints = [current + angle_difference(target, current) for current, target in zip(self.previous['joints'], pose['joints'])]
            self.send_position('joint', joints)
            issued_at = time.monotonic()
            self._preset = {'name': name, 'token': token, 'joints': joints, 'tolerances': pose['tolerances'], 'issued_at': issued_at, 'settled_at': None, 'deadline': issued_at + 120.0, 'done': False}
            self._preset_control = True
            return False
        self._ready()
        if self.previous['time'] > snapshot['time']:
            snapshot = self.previous
        now = time.monotonic()
        preset = self._preset
        if now > preset['deadline']:
            self.stop()
            raise NativeError('The calibrated %s position did not finish in time.' % name.capitalize())
        if preset['done']:
            return True
        fresh = snapshot.get('joints_time', 0) > preset['issued_at'] and snapshot.get('fifo_time', 0) > preset['issued_at']
        arrived = fresh and snapshot['fifo'] == 0 and all(abs(angle_difference(value, target)) <= tolerance for value, target, tolerance in zip(snapshot['joints'], preset['joints'], preset['tolerances'])) and all(abs(value) <= 2.0 for value in snapshot['joint_velocity'])
        if arrived:
            if preset['settled_at'] is None:
                preset['settled_at'] = snapshot['joints_time']
            elif snapshot['joints_time'] - preset['settled_at'] >= 0.08:
                preset['done'] = True
                return True
        else:
            preset['settled_at'] = None
        return False

    def stop(self, handover=False):
        if not self.initialized or not self.started:
            self.started = False
            self._preset = None
            self._preset_control = False
            return
        failures = []
        was_started = self.started
        self._preset = None
        if handover and not was_started:
            self._preset_control = False
            return
        if was_started and not handover:
            try:
                self._virtual_button()
            except NativeError as error:
                failures.append(str(error))
        try:
            self._call('EraseAllTrajectories')
        except NativeError as error:
            failures.append(str(error))
        if was_started and not handover:
            try:
                point = TrajectoryPoint()
                point.Position.Type = 7 if self._kind == 'cartesian' else 8
                point.Position.HandMode = 2
                self._call('SendBasicTrajectory', point)
            except NativeError as error:
                failures.append(str(error))
        released = not was_started
        if was_started or not handover:
            try:
                self._call('StopControlAPI')
                released = True
            except NativeError as error:
                failures.append(str(error))
        self.started = not released
        self._preset_control = False
        if released and was_started and not handover:
            try:
                # API Cartesian control does not imply joystick Cartesian
                # control: the physical controller retains its prior mode.
                # Change its mode only after returning ownership.
                snapshot = self.read()
                if not snapshot['joystick'] and snapshot['native_limits']['context'] != 'cartesian':
                    self._call('SetCartesianControl')
                    if self.read()['native_limits']['context'] != 'cartesian':
                        failures.append('Physical joystick did not return to Cartesian control.')
            except NativeError as error:
                failures.append(str(error))
        if failures:
            raise NativeError('Robot stop failed: %s' % ' '.join(failures))

    def restore_joystick_cartesian(self):
        if self.started:
            raise NativeError('Stop API motion before restoring joystick mode.')
        snapshot = self.read()
        self._ready(False)
        if snapshot['native_limits']['context'] == 'cartesian':
            return
        # SetCartesianControl applies to the current owner. Starting API
        # control first would only switch the API, then restore the joystick's
        # previous Joint mode when StopControlAPI hands ownership back.
        self._call('SetCartesianControl')
        if self.read()['native_limits']['context'] != 'cartesian':
            raise NativeError('The physical joystick did not return to Cartesian control.')

    def recover(self):
        return self.read()

    def fault_diagnostics(self, snapshot):
        error_log = {'available': all(name in self.functions for name in ('GetSystemErrorCount', 'GetSystemError')), 'count': None, 'count_code': None, 'errors': [], 'truncated': False}
        result = {'snapshot': snapshot, 'error_log': error_log}
        if not self.connected:
            error_log['message'] = 'The robot is disconnected.'
            return result
        if not error_log['available']:
            error_log['message'] = 'Robot error log getters are unavailable.'
            return result
        try:
            count = ctypes.c_uint()
            code = self.functions['GetSystemErrorCount'](ctypes.byref(count))
            error_log['count_code'] = int(code)
            if code != 1:
                return result
            error_log['count'] = int(count.value)
            deadline = time.monotonic() + 2.0
            for index in range(min(count.value, 100)):
                if time.monotonic() >= deadline:
                    break
                error = SystemError()
                code = self.functions['GetSystemError'](index, ctypes.byref(error))
                record = {'index': index, 'code': int(code)}
                error_log['errors'].append(record)
                if code != 1:
                    break
                for name, *_ in error._fields_:
                    value = getattr(error, name)
                    record[name] = list(value) if isinstance(value, ctypes.Array) else int(value)
                record['ErrorTypeName'] = ERROR_TYPES[error.ErrorType] if 0 <= error.ErrorType < len(ERROR_TYPES) else 'Unknown'
            error_log['truncated'] = len(error_log['errors']) < count.value
        except Exception as error:
            error_log['message'] = str(error)
            error_log['truncated'] = error_log['count'] is not None and len(error_log['errors']) < error_log['count']
        return result

    def close(self):
        errors = []
        try:
            if self.started:
                try:
                    self.stop()
                except NativeError as error:
                    errors.append(str(error))
            if self.initialized:
                try:
                    self._call('CloseAPI')
                except NativeError as error:
                    errors.append(str(error))
        finally:
            self.initialized = self.connected = self.started = False
            self.serial = self.model = self.identity_source = ''
            self.firmware = self.preset_source = ''
            self.code_version = 0
            self.identity_verified = False
            self.identity_aliases = ()
            self.previous = None
            self._preset = None
            self._preset_mapping = None
            self._preset_mapping_error = None
            self._presets = {}
            self._preset_error = None
            self._release()
        if errors:
            raise NativeError(' '.join(errors))
