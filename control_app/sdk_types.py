from ctypes import Structure, c_bool, c_char, c_double, c_float, c_int, c_short, c_ubyte, c_uint, c_ushort


class KinovaDevice(Structure):
    _fields_ = [('SerialNumber', c_char * 20), ('Model', c_char * 20), ('VersionMajor', c_int), ('VersionMinor', c_int), ('VersionRelease', c_int), ('DeviceType', c_int), ('DeviceID', c_int)]


class RobotIdentity(Structure):
    _fields_ = [('SerialNumber', c_char * 20), ('Model', c_char * 20), ('CodeVersion', c_uint), ('RobotType', c_int)]


class AngularInfo(Structure):
    _fields_ = [('Actuator%d' % i, c_float) for i in range(1, 8)]


class CartesianInfo(Structure):
    _fields_ = [(name, c_float) for name in ('X', 'Y', 'Z', 'ThetaX', 'ThetaY', 'ThetaZ')]


class FingersPosition(Structure):
    _fields_ = [('Finger%d' % i, c_float) for i in range(1, 4)]


class AngularPosition(Structure):
    _fields_ = [('Actuators', AngularInfo), ('Fingers', FingersPosition)]


class CartesianPosition(Structure):
    _fields_ = [('Coordinates', CartesianInfo), ('Fingers', FingersPosition)]


class UserPosition(Structure):
    _fields_ = [('Type', c_int), ('Delay', c_float), ('CartesianPosition', CartesianInfo), ('Actuators', AngularInfo), ('HandMode', c_int), ('Fingers', FingersPosition)]


class Limitation(Structure):
    _fields_ = [(name, c_float) for name in ('speedParameter1', 'speedParameter2', 'speedParameter3', 'forceParameter1', 'forceParameter2', 'forceParameter3', 'accelerationParameter1', 'accelerationParameter2', 'accelerationParameter3')]


class TrajectoryPoint(Structure):
    _fields_ = [('Position', UserPosition), ('LimitationsActive', c_int), ('SynchroType', c_int), ('Limitations', Limitation)]


class TrajectoryFIFO(Structure):
    _fields_ = [('TrajectoryCount', c_uint), ('UsedPercentage', c_float), ('MaxSize', c_uint)]


class JoystickCommand(Structure):
    _fields_ = [('ButtonValue', c_short * 16)] + [(name, c_float) for name in ('InclineLeftRight', 'InclineForwardBackward', 'Rotate', 'MoveLeftRight', 'MoveForwardBackward', 'PushPull')]


class QuickStatus(Structure):
    _fields_ = [(name, c_ubyte) for name in ('Finger1Status', 'Finger2Status', 'Finger3Status', 'RetractType', 'RetractComplexity', 'ControlEnableStatus', 'ControlActiveModule', 'ControlFrameType', 'CartesianFaultState', 'ForceControlStatus', 'CurrentLimitationStatus', 'RobotType', 'RobotEdition', 'TorqueSensorsStatus')]


class SystemStatus(Structure):
    _fields_ = [(name, c_uint) for name in ('JoystickActive', 'RetractStatus', 'DrinkingMode', 'ArmLaterality', 'TranslationActive', 'RotationActive', 'FingersActive', 'WarningOverchargeForce', 'WarningOverchargeFingers', 'WarningLowVoltage', 'MajorErrorOccured')]


class SystemError(Structure):
    _fields_ = [('ErrorHeader', c_uint), ('ErrorType', c_int), ('FirmwareVersion', c_int), ('KeosVersion', c_int), ('SystemTime', c_uint), ('LayerErrorStatus', c_bool * 7), ('LifeTime', c_int), ('DataCount', c_int), ('Data', c_uint * 50)]


class GeneralInformations(Structure):
    _fields_ = [('TimeAbsolute', c_double), ('TimeFromStartup', c_double), ('IndexStartup', c_uint), ('ExpansionLong1', c_int), ('TimeStampSavings', c_float), ('ExpansionFloat', c_float), ('SupplyVoltage', c_float), ('TotalCurrent', c_float), ('Power', c_float), ('AveragePower', c_float), ('AccelerationX', c_float), ('AccelerationY', c_float), ('AccelerationZ', c_float), ('SensorExpansion1', c_float), ('SensorExpansion2', c_float), ('SensorExpansion3', c_float), ('CodeVersion', c_uint), ('CodeRevision', c_uint), ('Status', c_ushort), ('Controller', c_ushort), ('ControlMode', c_ushort), ('HandMode', c_ushort), ('ConnectedActuatorCount', c_ushort), ('PositionType', c_ushort), ('ErrorsSpiExpansion1', c_ushort), ('ErrorsSpiExpansion2', c_ushort), ('ErrorsMainSPICount', c_ushort), ('ErrorsExternalSPICount', c_ushort), ('ErrorsMainCANCount', c_ushort), ('ErrorsExternalCANCount', c_ushort), ('ActualSystemStatus', SystemStatus), ('Position', UserPosition), ('Command', UserPosition), ('Current', UserPosition), ('Force', UserPosition), ('ActualLimitations', Limitation), ('ControlIncrement', c_float * 7), ('FingerControlIncrement', c_float * 3), ('ActualJoystickCommand', JoystickCommand), ('PeripheralsConnected', c_uint * 4), ('PeripheralsDeviceID', c_uint * 4), ('ActuatorsTemperatures', c_float * 7), ('FingersTemperatures', c_float * 3), ('FutureTemperatures', c_float * 3), ('ActuatorsCommErrors', c_int * 7), ('FingersCommErrors', c_int * 3), ('ExpansionLong2', c_int), ('ControlTimeAbsolute', c_double), ('ControlTimeFromStartup', c_double), ('ExpansionsBytes', c_ubyte * 192)]


class ClientConfigurations(Structure):
    _fields_ = [('ClientID', c_char * 20), ('ClientName', c_char * 20), ('Organization', c_char * 20), ('Serial', c_char * 20), ('Model', c_char * 20), ('Laterality', c_int), ('MaxTranslationVelocity', c_float), ('MaxOrientationVelocity', c_float), ('MaxTranslationAcceleration', c_float), ('MaxOrientationAcceleration', c_float), ('MaxForce', c_float), ('Sensibility', c_float), ('DrinkingHeight', c_float), ('ComplexRetractActive', c_int), ('RetractedPositionAngle', c_float), ('RetractedPositionCount', c_int), ('RetractPositions', UserPosition * 20), ('DrinkingDistance', c_float), ('Fingers2and3Inverted', c_int), ('DrinkingLenght', c_float), ('DeletePreProgrammedPositionsAtRetract', c_int), ('EnableFlashErrorLog', c_int), ('EnableFlashPositionLog', c_int), ('RobotConfigSelect', c_int), ('TorqueSensorsEnable', c_int), ('FrameType', c_int), ('Expansion', c_int * 195)]


class Finger(Structure):
    _fields_ = [('ID', c_char * 20)] + [(name, c_float) for name in ('ActualCommand', 'ActualSpeed', 'ActualForce', 'ActualAcceleration', 'ActualCurrent', 'ActualPosition', 'ActualAverageCurrent', 'ActualTemperature')] + [('CommunicationErrors', c_int), ('OscillatorTuningValue', c_int)] + [(name, c_float) for name in ('CycleCount', 'RunTime', 'PeakMaxTemp', 'PeakMinTemp', 'PeakCurrent', 'MaxSpeed', 'MaxForce', 'MaxAcceleration', 'MaxCurrent', 'MaxAngle', 'MinAngle')] + [('DeviceID', c_uint), ('CodeVersion', c_uint)] + [(name, c_ushort) for name in ('IsFingerInit', 'Index', 'FingerAddress', 'IsFingerConnected')]


class Gripper(Structure):
    _fields_ = [('Model', c_char * 20), ('Fingers', Finger * 3)]


class StickEvents(Structure):
    _fields_ = [('Minus', c_ubyte), ('Plus', c_ubyte)]


class ButtonEvents(Structure):
    _fields_ = [(name, c_ubyte) for name in ('OneClick', 'TwoClick', 'HoldOneSec', 'HoldTwoSec', 'HoldThreeSec', 'HoldFourSec', 'HoldDown')]


class ControlsModeMap(Structure):
    _fields_ = [('DiagonalsLocked', c_int), ('Expansion', c_int), ('ControlSticks', StickEvents * 6), ('ControlButtons', ButtonEvents * 26)]


class ControlMapping(Structure):
    _fields_ = [('NumOfModesA', c_int), ('NumOfModesB', c_int), ('ActualModeA', c_int), ('ActualModeB', c_int), ('Mode', c_int), ('ModeControlsA', ControlsModeMap * 6), ('ModeControlsB', ControlsModeMap * 6)]


class ControlMappingCharts(Structure):
    _fields_ = [('NumOfConfiguredMapping', c_int), ('ActualControlMapping', c_int), ('Mapping', ControlMapping * 6)]
