import copy
import math
import secrets
import threading
import time

from control_app.motion_math import bounded, difference, exponential, jog_cartesian, multiply, profile, rotate, rotation, rotation_angles, rotation_vector, transpose
from control_app.native import JoystickOverride, NativeError
from control_app.storage import AppError, DEFAULT_TOLERANCES, name, number, tolerances, vector


class Controller:
    def __init__(self, robot_factory, storage, clock=time.monotonic, autostart=True):
        self.factory, self.storage, self.clock = robot_factory, storage, clock
        self.lock = threading.RLock()
        self.shutdown = threading.Event()
        self.robot = None
        self.snapshot = None
        self.identity = {'serial': '', 'model': ''}
        self.identity_aliases = set()
        self.sessions = {}
        self.operation = None
        self.pending_stop = False
        self.connected = False
        self.ready = False
        self.status = 'Connecting'
        self.message = 'Connecting to USB.'
        self.error = ''
        self.reference = 'native'
        self.defaults = dict(DEFAULT_TOLERANCES)
        self.next_connect = 0
        self.next_read = 0
        self.fault_key = None
        self.diagnostic_log = ''
        self.diagnostic_error = ''
        self.pending_interruption = None
        self.thread = None
        if autostart:
            self.thread = threading.Thread(target=self._loop, name='kinova-control', daemon=True)
            self.thread.start()

    def register(self, client):
        if not isinstance(client, str) or not 8 <= len(client) <= 100 or any(not (char.isascii() and (char.isalnum() or char in '_-')) for char in client):
            raise AppError('Invalid browser session.')
        with self.lock:
            previous = self.sessions.get(client)
            token = previous['token'] if previous else secrets.token_hex(24)
            self.sessions[client] = {'token': token, 'seen': self.clock()}
            return token

    def authenticate(self, client, token):
        with self.lock:
            if not isinstance(client, str):
                raise AppError('Invalid control session.', 403)
            record = self.sessions.get(client)
            if not record or not isinstance(token, str) or not secrets.compare_digest(record['token'], token):
                raise AppError('Invalid control session.', 403)

    def heartbeat(self, client):
        with self.lock:
            if client not in self.sessions:
                raise AppError('Browser session expired.', 403)
            self.sessions[client]['seen'] = self.clock()

    def disconnect(self, client):
        with self.lock:
            self.sessions.pop(client, None)
            if self.operation and self.operation['client'] == client:
                self._cancel('Browser disconnected.')

    def state(self):
        with self.lock:
            snapshot = copy.deepcopy(self.snapshot)
            if snapshot:
                snapshot.pop('fingers_raw', None)
                snapshot.pop('fingers_velocity_raw', None)
            motion = self.operation
            warning = '; '.join(snapshot.get('fault_reasons', [])) if snapshot and snapshot.get('fault') else ''
            return {'connected': self.connected, 'ready': self.ready, 'busy': bool(motion), 'status': self.status, 'message': self.message, 'error': self.error, 'warning': warning, 'identity': dict(self.identity), 'snapshot': snapshot, 'limits': copy.deepcopy(self.robot.limits) if self.robot and self.connected else {'joint': [], 'cartesian': [], 'gripper': []}, 'tolerances': dict(self.defaults), 'reference': self.reference, 'motion': {'kind': motion['kind'], 'step': motion.get('index', 0) + 1, 'total': len(motion.get('blocks', [None]))} if motion else None, 'speed_source': self.robot.speed_source if self.robot and self.connected else '', 'data_directory': str(self.storage.root), 'diagnostic_log': self.diagnostic_log, 'diagnostic_error': self.diagnostic_error}

    def _bind_identity(self):
        serial = getattr(self.robot, 'serial', None)
        model = getattr(self.robot, 'model', None)
        if not isinstance(serial, str) or not serial.strip() or not isinstance(model, str) or not model.strip() or getattr(self.robot, 'identity_verified', True) is not True:
            raise NativeError('Robot identity is unavailable; reconnecting USB.')
        serial, model = serial.strip(), model.strip()
        if self.identity['serial'] and self.identity['serial'] != serial:
            raise NativeError('A different robot is connected. Reconnect ' + self.identity['serial'] + '.')
        aliases = getattr(self.robot, 'identity_aliases', ())
        if not isinstance(aliases, (list, tuple, set)) or any(not isinstance(alias, str) or not alias.strip() for alias in aliases):
            raise NativeError('The robot returned invalid identity aliases.')
        self.identity = {'serial': serial, 'model': model}
        self.identity_aliases.update(alias.strip() for alias in aliases)
        self.identity_aliases.add(serial)

    def _validate_snapshot_identity(self, snapshot):
        if not isinstance(snapshot, dict) or snapshot.get('identity_verified', True) is not True or snapshot.get('serial') != self.identity['serial']:
            raise NativeError('Robot identity changed or is unavailable; reconnecting USB.')
        snapshot['model'] = self.identity['model']

    def capture(self, label, overwrite=False):
        with self.lock:
            if not self.connected or not self.snapshot or self.clock() - self.snapshot['time'] > 1:
                raise AppError('No fresh robot position is available.', 409)
            data = {key: copy.deepcopy(self.snapshot[key]) for key in ('joints', 'cartesian', 'gripper', 'serial', 'model')}
            data['name'] = name(label)
        return self.storage.save('positions', label, data, overwrite)

    def manage_library(self, client, action, payload):
        with self.lock:
            if client not in self.sessions:
                raise AppError('Browser session expired.', 403)
            self.sessions[client]['seen'] = self.clock()
            if self.operation:
                raise AppError('Stop motion before changing stored data.', 409)
            if action == 'rename':
                return self.storage.rename(payload.get('kind'), payload.get('name'), payload.get('new_name'), payload.get('overwrite', False))
            if action == 'delete':
                return self.storage.delete(payload.get('kind'), payload.get('name'), payload.get('force', False))
            raise AppError('Invalid data operation.')

    def set_frame(self, client, frame):
        if frame not in ('native', 'base', 'tool'):
            raise AppError('Invalid coordinate reference.')
        with self.lock:
            self._available(client)
            if self.operation:
                raise AppError('Stop motion before changing the coordinate reference.', 409)
            self.reference = frame
            return {'reference': frame}

    def _available(self, client):
        if client not in self.sessions:
            raise AppError('Browser session expired.', 403)
        self.sessions[client]['seen'] = self.clock()
        if not self.connected or not self.ready or not self.snapshot:
            raise AppError(self.message or 'The robot is unavailable.', 409)
        if self.snapshot.get('joystick'):
            raise AppError('The physical joystick has control.', 409)
        if self.clock() - self.snapshot['time'] > 1:
            raise AppError('Robot feedback is stale.', 409)

    def _check_target(self, target):
        if len(target['joints']) != len(self.robot.limits['joint']):
            raise AppError('The point has a different joint count.')
        if target.get('serial') and target['serial'].strip() not in self.identity_aliases:
            raise AppError('The point belongs to a different robot.')

    def command(self, client, payload):
        if not isinstance(payload, dict):
            raise AppError('Invalid command.')
        action = payload.get('action')
        with self.lock:
            if client not in self.sessions:
                raise AppError('Browser session expired.', 403)
            self.sessions[client]['seen'] = self.clock()
            if action == 'stop':
                self._cancel('Stopped.')
                return {'accepted': True}
            if action == 'joystick_cartesian':
                self._available(client)
                if self.operation:
                    raise AppError('Stop motion before restoring joystick mode.', 409)
                try:
                    self.robot.restore_joystick_cartesian()
                    self.snapshot = self.robot.read()
                    self._validate_snapshot_identity(self.snapshot)
                except NativeError as error:
                    self.error = str(error)
                    self.status, self.message = 'Error', str(error)
                    raise AppError(str(error), 409) from error
                self.error = ''
                self.status, self.message = 'Ready', 'Physical joystick returned to Cartesian control.'
                return {'accepted': True}
            if action in ('jog_keepalive', 'jog_release'):
                motion = self.operation
                if motion and motion['kind'] == 'jog' and motion['client'] == client and motion['jog_id'] == payload.get('jog_id'):
                    if action == 'jog_release':
                        self._cancel('Stopped.')
                    else:
                        motion['expires'] = self.clock() + 0.4
                return {'accepted': True}
            self._available(client)
            if self.operation and action not in ('home', 'retract'):
                raise AppError('A motion is already running.', 409)
            prefs = tolerances(payload.get('tolerances', self.defaults))
            operation = {'client': client, 'created': self.clock(), 'next_send': 0, 'started': False, 'held': {}, 'tolerances': prefs}
            if action in ('home', 'retract'):
                operation.update(kind='preset', preset=action)
            elif action == 'jog':
                group = payload.get('group')
                if group not in ('joint', 'cartesian', 'gripper'):
                    raise AppError('Invalid motion group.')
                axis = payload.get('axis')
                if isinstance(axis, bool) or not isinstance(axis, int) or not 0 <= axis < len(self.robot.limits[group]):
                    raise AppError('Invalid motion axis.')
                direction = payload.get('direction')
                if isinstance(direction, bool) or direction not in (-1, 1):
                    raise AppError('Invalid motion direction.')
                identifier = payload.get('jog_id')
                if not isinstance(identifier, str) or not 1 <= len(identifier) <= 100:
                    raise AppError('Invalid jog identifier.')
                operation.update(kind='jog', group=group, axis=axis, direction=direction, speed=number(payload.get('speed'), 'Jog speed', 0.001, self.robot.limits[group][axis]), jog_id=identifier, expires=self.clock() + 0.4)
            elif action == 'move':
                group = payload.get('group')
                if group not in ('joint', 'cartesian', 'gripper'):
                    raise AppError('Invalid motion group.')
                targets = vector(payload.get('targets'), len(self.robot.limits[group]), 'Targets') if group == 'gripper' else vector(payload.get('targets'), len(self.robot.limits[group]), 'Targets', -10000, 10000)
                speeds = vector(payload.get('speeds'), len(targets), 'Speeds', 0.001)
                if any(value > cap for value, cap in zip(speeds, self.robot.limits[group])):
                    raise AppError('A speed exceeds the configured limit.')
                current = self.snapshot['joints' if group == 'joint' else group]
                axis = payload.get('axis')
                if axis is not None:
                    if isinstance(axis, bool) or not isinstance(axis, int) or not 0 <= axis < len(targets):
                        raise AppError('Invalid motion axis.')
                    targets = [value if index == axis else current[index] for index, value in enumerate(targets)]
                target = {key: copy.deepcopy(self.snapshot[key]) for key in ('joints', 'cartesian', 'gripper', 'serial')}
                target['joints' if group == 'joint' else group] = targets
                self._check_target(target)
                operation.update(kind='move', block={'target': target, 'motion': 'cartesian' if group == 'cartesian' else 'joint', 'order': 'sequential', 'timing': 'speed', 'speed': 100, 'duration': 3, 'dwell': 0, 'tolerances': prefs, 'only': group, 'speeds': speeds})
            elif action in ('position', 'flow'):
                if action == 'position':
                    mode, order = payload.get('motion', 'joint'), payload.get('order', 'sequential')
                    if mode not in ('joint', 'cartesian') or order not in ('sequential', 'simultaneous'):
                        raise AppError('Invalid motion settings.')
                    blocks = [{'position': name(payload.get('name')), 'motion': mode, 'order': order, 'timing': 'speed', 'speed': number(payload.get('speed', 100), 'Speed percentage', 0.1, 100), 'duration': 3, 'dwell': 0, 'tolerances': prefs}]
                    blocks[0]['target'] = self.storage.read('positions', blocks[0]['position'])
                    operation.update(kind='move', block=blocks[0])
                else:
                    raw = self.storage.read('flows', payload['name'])['steps'] if payload.get('name') else payload.get('steps')
                    blocks = self.storage.resolve(raw)
                    if not blocks:
                        raise AppError('Add an action before playing the sequence.')
                    operation.update(kind='flow', blocks=blocks, index=0)
                previous = None
                for block in blocks:
                    if 'target' in block:
                        self._check_target(block['target'])
                        if previous and block['timing'] == 'duration':
                            self._check_duration(previous, block)
                        previous = block['target']
                    else:
                        previous = None
            else:
                raise AppError('Unknown motion command.')
            if self.operation:
                self._cancel('Previous motion cancelled.')
            self.defaults = prefs
            self.operation = operation
            self.error = ''
            self.status, self.message = 'Moving', 'Motion accepted.'
            return {'accepted': True}

    def _cancel(self, message, error=False):
        if self.operation and self.operation['kind'] == 'flow' and message != 'Sequence complete.':
            self.pending_interruption = {
                'reason': message,
                'event': 'sequence_interrupted',
                'error': bool(error),
                'motion': self._motion_context(self.operation),
                'snapshot': copy.deepcopy(self.snapshot),
            }
        self.operation = None
        self.pending_stop = True
        self.message = message
        self.error = message if error else ''
        self.status = 'Error' if error else 'Ready' if self.ready else 'Recovering'

    def _minimums(self, start, block):
        target, kind = block['target'], block['motion']
        factor = block.get('speed', 100) / 100
        if kind == 'joint':
            values = [abs(difference(goal, actual)) / (cap * factor) for goal, actual, cap in zip(target['joints'], start['joints'], self.robot.limits['joint'])]
            arm = max(values, default=0)
        else:
            translation = math.sqrt(sum((goal - actual)**2 for goal, actual in zip(target['cartesian'][:3], start['cartesian'][:3])))
            orientation = rotation_vector(multiply(transpose(rotation(start['cartesian'][3:])), rotation(target['cartesian'][3:])))
            angular = math.sqrt(sum(value*value for value in orientation))
            arm = max(translation / (min(self.robot.limits['cartesian'][:3]) * factor), angular / (min(self.robot.limits['cartesian'][3:]) * factor))
        grip = max((abs(goal - actual) / (cap * factor) for goal, actual, cap in zip(target['gripper'], start['gripper'], self.robot.limits['gripper'])), default=0)
        if block.get('only') == 'gripper':
            arm = 0
        elif block.get('only') in ('joint', 'cartesian'):
            grip = 0
        return arm, grip

    def _check_duration(self, start, block):
        arm, grip = self._minimums(start, block)
        minimum = max(arm, grip) if block['order'] == 'simultaneous' else arm + grip
        if block['duration'] + 1e-6 < minimum:
            raise AppError('Movement duration is too short; at least %.3f s is required.' % minimum)
        return arm, grip

    def _joint_values(self, current, target):
        values = []
        for axis, (actual, goal) in enumerate(zip(current, target), 1):
            nearest = actual + difference(goal, actual)
            if abs(nearest) > 9999.0 and abs(nearest) > abs(actual) + 0.1:
                raise AppError('Joint %d shortest path crosses the observed 10000-degree angle boundary (target %.1f degrees). Check a safe path away from the boundary before replaying.' % (axis, nearest))
            values.append(nearest)
        return values

    def _begin_block(self, motion, block):
        now = self.clock()
        if block.get('preset'):
            motion['phase'] = {'kind': 'preset', 'preset': block['preset'], 'token': secrets.token_hex(16), 'began': now, 'dwell': block.get('dwell', 0), 'arrived_at': None}
            motion['started'] = True
            return
        block = copy.deepcopy(block)
        start = copy.deepcopy(self.snapshot)
        target = block['target']
        held = {}
        for axis, hold in list(motion['held'].items()):
            if abs(target['gripper'][axis] - hold[0]) <= block['tolerances']['gripper']:
                target['gripper'][axis] = hold[1]
                held[axis] = hold[1]
            else:
                del motion['held'][axis]
        if block['timing'] == 'duration':
            arm_time, grip_time = self._check_duration(start, block)
            if block['order'] == 'simultaneous':
                arm_time = grip_time = block['duration']
            elif arm_time + grip_time > 0:
                scale = block['duration'] / (arm_time + grip_time)
                arm_time, grip_time = arm_time * scale, grip_time * scale
            else:
                arm_time, grip_time = block['duration'], 0
        else:
            arm_time, grip_time = 0, 0
        only = block.get('only')
        phase_kind = 'gripper' if only == 'gripper' else block['motion']
        if phase_kind == 'joint' and only != 'gripper':
            self._joint_values(start['joints'], target['joints'])
        if not motion['started']:
            self.robot.start(phase_kind)
            motion['started'] = True
        elif getattr(self.robot, 'kind', phase_kind) != phase_kind:
            self.robot.start(phase_kind)
        now = self.clock()
        phase = {'kind': phase_kind, 'block': block, 'start': start, 'began': now, 'duration': max(0.01, grip_time if phase_kind == 'gripper' else arm_time), 'grip_duration': max(0.01, grip_time), 'grip_time': grip_time, 'stage': 'gripper' if only == 'gripper' else 'arm', 'reference': copy.deepcopy(start), 'progress': [now] * 2, 'grip_reference': list(start['gripper']), 'accepted': {}, 'last_velocity': {}, 'arrived_at': None, 'dwell': block['dwell']}
        if block['order'] == 'simultaneous' and only != 'gripper':
            phase['stage'] = 'simultaneous'
        phase['response'] = 0.025 if motion['kind'] == 'flow' else 0.03
        # Native Cartesian position trajectories can stop a few millimeters
        # outside the requested tolerance, even for a repeated arm target.
        # Use the same feedback-controlled Cartesian path as slower steps.
        phase['native'] = motion['kind'] == 'flow' and block['motion'] == 'joint' and block['timing'] == 'speed' and block['speed'] == 100
        phase['native_sent'] = False
        phase['native_cleared'] = False
        if phase['native']:
            phase['accepted'].update(held)
        phase['contact_retargeted'] = set(phase['accepted'])
        phase['rotation_start'] = rotation(start['cartesian'][3:])
        phase['rotation_delta'] = rotation_vector(multiply(transpose(phase['rotation_start']), rotation(target['cartesian'][3:])))
        motion['phase'] = phase
        self.message = 'Moving ' + block.get('position', phase_kind) + '.'

    def _advance(self, motion):
        if motion['kind'] != 'flow':
            self._cancel('Motion complete.')
            return
        motion['index'] += 1
        motion.pop('phase', None)
        if motion['index'] == len(motion['blocks']):
            self._cancel('Sequence complete.')

    def _grip_arrived(self, motion, phase, now):
        block, snapshot = phase['block'], self.snapshot
        prefs = block['tolerances']
        target, start = block['target']['gripper'], phase['start']['gripper']
        arrived = True
        factor = block['speed'] / 100
        caps = block.get('speeds') if block.get('only') == 'gripper' else [cap * factor for cap in self.robot.limits['gripper']]
        for axis in range(2):
            actual = snapshot['gripper'][axis]
            if abs(actual - phase['grip_reference'][axis]) >= 6:
                phase['grip_reference'][axis] = actual
                phase['progress'][axis] = now
            error = target[axis] - actual
            if axis in phase['accepted']:
                if abs(actual - phase['accepted'][axis]) > max(prefs['gripper'], 6):
                    raise AppError('The accepted grip position changed.')
                continue
            if abs(error) <= prefs['gripper']:
                continue
            # Finger feedback moves in steps of about six raw units. A small
            # overshoot while closing has already reached the requested grip;
            # reversing to remove it can leave the SDK alternating in place.
            if target[axis] - start[axis] > prefs['gripper'] and -max(prefs['gripper'], 60.0) <= error < 0:
                motion['held'][axis] = (target[axis], actual)
                continue
            steady = now - phase['progress'][axis] >= prefs['settle']
            closing = target[axis] - start[axis] > prefs['gripper'] and actual >= start[axis] - prefs['gripper']
            if closing and prefs['gripper'] < error <= prefs['grip'] and steady:
                phase['accepted'][axis] = actual
                motion['held'][axis] = (target[axis], actual)
                continue
            if now - phase['progress'][axis] > max(3.0, prefs['settle'] + 1, 12 / caps[axis]):
                raise AppError('Gripper motion is blocked outside its tolerance.')
            arrived = False
        return arrived

    def _arm_arrived(self, phase):
        block, snapshot = phase['block'], self.snapshot
        prefs, target = block['tolerances'], block['target']
        if phase['kind'] == 'joint':
            return all(abs(difference(goal, actual)) <= prefs['joint'] for goal, actual in zip(target['joints'], snapshot['joints']))
        linear = all(abs(goal - actual) <= prefs['position'] for goal, actual in zip(target['cartesian'][:3], snapshot['cartesian'][:3]))
        angular = rotation_vector(multiply(transpose(rotation(snapshot['cartesian'][3:])), rotation(target['cartesian'][3:])))
        return linear and math.sqrt(sum(value*value for value in angular)) <= prefs['orientation']

    def _project_values(self, phase, key, now):
        sample = self.snapshot.get('cartesian_time' if key == 'cartesian' else 'joints_time', self.snapshot['time'])
        field = 'joints' if key == 'joint' else key
        history = phase.setdefault('projected', {}).get(key)
        if history is None or sample > history['sample']:
            history = {'sample': sample, 'time': sample, 'values': list(self.snapshot[field])}
            phase['projected'][key] = history
        elapsed = min(0.1, max(0.0, now - history['time']))
        velocities = phase['last_velocity'].get(key, [0.0] * len(history['values']))
        if key == 'cartesian':
            translation = [value + velocity * elapsed for value, velocity in zip(history['values'][:3], velocities[:3])]
            matrix = multiply(rotation(history['values'][3:]), exponential([velocity * elapsed for velocity in velocities[3:]]))
            history['values'] = translation + rotation_angles(matrix)
        else:
            history['values'] = [value + velocity * elapsed for value, velocity in zip(history['values'], velocities)]
        history['time'] = now
        return history['values']

    def _servo(self, actual, start, goal, caps, prefs, phase, now, angular=False):
        timed = phase['block']['timing'] == 'duration'
        elapsed = now - phase['began']
        _, rate = profile(elapsed, phase['duration']) if timed else (1, 0)
        key = 'gripper' if phase['stage'] == 'gripper' or phase['kind'] == 'gripper' or actual is self.snapshot['gripper'] else 'joint' if angular else 'cartesian'
        measured = actual
        projected = self._project_values(phase, key, now)
        result = []
        for reported, predicted, s, g, cap in zip(measured, projected, start, goal, caps):
            delta = difference(g, s) if angular else g - s
            measured_error = difference(g, reported) if angular else g - reported
            projected_error = difference(g, predicted) if angular else g - predicted
            command = delta * rate if timed and elapsed < phase['duration'] else projected_error / phase['response']
            if abs(measured_error) <= prefs:
                command = 0
            elif command * measured_error <= 0 or abs(projected_error) <= prefs:
                # Prediction can cross the target before a fresh SDK position
                # arrives. Keep a bounded correction until measured feedback
                # actually satisfies the same tolerance used by arrival.
                command = measured_error / 0.15
            result.append(max(-cap, min(cap, command)))
        return result

    def _send_phase(self, phase, **values):
        now = self.clock()
        for key in values:
            self._project_values(phase, 'joint' if key == 'joints' else key, now)
        self.robot.send_velocity(**values)
        for key, value in values.items():
            phase['last_velocity']['joint' if key == 'joints' else key] = list(value)

    def _halt_phase(self, phase):
        values = {'gripper': [0.0, 0.0]}
        if phase['kind'] != 'gripper':
            values['joints' if phase['kind'] == 'joint' else 'cartesian'] = [0.0] * len(self.robot.limits[phase['kind']])
        self._send_phase(phase, **values)

    def _feedback_time(self, phase):
        joint = self.snapshot.get('joints_time', self.snapshot['time'])
        if phase['kind'] in ('joint', 'gripper') or phase['stage'] == 'gripper':
            return joint
        cartesian = self.snapshot.get('cartesian_time', self.snapshot['time'])
        return min(joint, cartesian) if phase['stage'] == 'simultaneous' else cartesian

    def _native_feedback(self):
        latest = getattr(self.robot, 'previous', None)
        if isinstance(latest, dict) and latest.get('joints_time', latest.get('time', 0)) > self.snapshot.get('joints_time', self.snapshot['time']):
            return latest
        return self.snapshot

    def _native_grip_target(self, phase):
        target = list(phase['block']['target']['gripper'])
        raw = [target[0], target[0], target[1]]
        feedback = self._native_feedback()
        measured = feedback.get('fingers_raw') or [feedback['gripper'][0], feedback['gripper'][0], feedback['gripper'][1]]
        for axis in phase['accepted']:
            for finger in ((0, 1) if axis == 0 else (2,)):
                raw[finger] = measured[finger]
        return {'raw': raw} if phase['accepted'] else target

    def _native_issue(self, phase, arm_done=False, grip_done=False):
        stage, block = phase['stage'], phase['block']
        if stage == 'gripper' or stage == 'simultaneous' and arm_done:
            if getattr(self.robot, 'kind', None) != 'gripper':
                self.robot.start('gripper')
            self.robot.send_position('gripper', phase['block']['target']['gripper'], None, self._native_grip_target(phase))
        else:
            kind = phase['kind']
            if getattr(self.robot, 'kind', kind) != kind:
                self.robot.start(kind)
            values = block['target']['joints' if kind == 'joint' else 'cartesian']
            if kind == 'joint':
                values = self._joint_values(self._native_feedback()['joints'], values)
            gripper = self._native_grip_target(phase) if stage == 'simultaneous' and not grip_done else None
            self.robot.send_position(kind, values, None, gripper)
        phase['issued_at'] = self.clock()
        phase['native_sent'] = True
        phase['native_cleared'] = False
        phase['arrived_at'] = None

    def _native_progress(self, phase, arm_done, now):
        if not arm_done:
            key = 'joints' if phase['kind'] == 'joint' else 'cartesian'
            threshold = 0.1 if key == 'joints' else 0.5
            if any(abs(difference(actual, previous) if key == 'joints' or axis >= 3 else actual - previous) > threshold for axis, (actual, previous) in enumerate(zip(self.snapshot[key], phase['reference'][key]))):
                phase['reference'] = copy.deepcopy(self.snapshot)
                phase['arm_progress'] = now
            if now - phase.get('arm_progress', phase['began']) > 3:
                raise AppError('Arm motion is blocked or its target is unreachable.')
        arm_time, grip_time = self._minimums(phase['start'], phase['block'])
        if now - phase['began'] > max(30, (arm_time + grip_time) * 2 + 10):
            raise AppError('Movement timed out.')

    def _native_stream(self, motion, phase, now):
        if not phase['native_sent']:
            self._native_issue(phase)
            return
        snapshot = self.snapshot
        if self._feedback_time(phase) <= phase['issued_at'] or snapshot.get('fifo_time', snapshot['time']) <= phase['issued_at']:
            return
        stage = phase['stage']
        arm_done = stage == 'gripper' or self._arm_arrived(phase)
        grip_done = stage == 'arm' or self._grip_arrived(motion, phase, now)
        self._native_progress(phase, arm_done, now)
        new_contact = set(phase['accepted']) - phase['contact_retargeted']
        if new_contact:
            self.robot.clear_trajectories()
            phase['contact_retargeted'].update(new_contact)
            if arm_done and grip_done:
                phase['issued_at'] = self.clock()
                phase['native_cleared'] = True
                phase['arrived_at'] = None
            else:
                self._native_issue(phase, arm_done, grip_done)
            return
        if not arm_done or not grip_done:
            phase['arrived_at'] = None
            return
        velocities = []
        if stage != 'gripper':
            velocities.extend(snapshot['joint_velocity'] if phase['kind'] == 'joint' else snapshot['cartesian_velocity'])
        if stage != 'arm':
            velocities.extend(snapshot['gripper_velocity'])
        if any(abs(value) > (20 if stage == 'gripper' else 2) for value in velocities):
            phase['arrived_at'] = None
            return
        if not phase['native_cleared']:
            if stage != 'arm':
                for axis, (target, start, actual) in enumerate(zip(phase['block']['target']['gripper'], phase['start']['gripper'], snapshot['gripper'])):
                    if axis not in phase['accepted'] and target - start > phase['block']['tolerances']['gripper'] and actual >= start - phase['block']['tolerances']['gripper']:
                        motion['held'][axis] = (target, actual)
                        phase['accepted'][axis] = actual
                        phase['contact_retargeted'].add(axis)
            self.robot.clear_trajectories()
            phase['issued_at'] = self.clock()
            phase['native_cleared'] = True
            return
        if snapshot['fifo'] != 0:
            phase['arrived_at'] = None
            return
        if phase['arrived_at'] is None:
            phase['arrived_at'] = now
        if now - phase['arrived_at'] < 0.08:
            return
        if stage == 'arm':
            phase['stage'] = 'gripper'
            phase['began'] = now
            phase['progress'] = [now] * 2
            phase['native_sent'] = False
            phase['arrived_at'] = None
            return
        if now - phase['arrived_at'] >= phase['dwell']:
            self._advance(motion)

    def _stream(self):
        motion = self.operation
        if not motion:
            return
        now = self.clock()
        session = self.sessions.get(motion['client'])
        if not session or now - session['seen'] > 1.5:
            self._cancel('Browser connection lost.')
            self._perform_stop()
            return
        if motion['kind'] == 'jog' and now >= motion['expires']:
            self._cancel('Jog released.')
            self._perform_stop()
            return
        if now < motion['next_send']:
            return
        deadline = motion['next_send']
        motion['next_send'] = deadline + 0.01 if deadline > 0 and now - deadline < 0.01 else now + 0.01
        if motion['kind'] == 'jog':
            group = motion['group']
            if not motion['started']:
                self.robot.start(group)
                motion['started'] = True
            values = [0.0] * len(self.robot.limits[group])
            values[motion['axis']] = motion['direction'] * motion['speed']
            if group == 'cartesian':
                values = jog_cartesian(values, self.snapshot['cartesian'][3:], self.reference)
            self.robot.send_velocity(**{'joints' if group == 'joint' else group: values})
            return
        if 'phase' not in motion:
            block = motion['blocks'][motion['index']] if motion['kind'] == 'flow' else ({'preset': motion['preset']} if motion['kind'] == 'preset' else motion['block'])
            self._begin_block(motion, block)
            now = self.clock()
        phase = motion['phase']
        if phase['kind'] == 'preset':
            if now - phase['began'] > 90:
                raise AppError('Native ' + phase['preset'].capitalize() + ' did not complete.')
            if phase['arrived_at'] is not None:
                if now - phase['arrived_at'] >= phase['dwell']:
                    self._advance(motion)
            elif self.robot.preset_tick(phase['preset'], self.snapshot, token=phase['token']):
                phase['arrived_at'] = self.clock()
                if phase['dwell'] == 0:
                    self._advance(motion)
            return
        if phase['native']:
            self._native_stream(motion, phase, now)
            return
        block, snapshot = phase['block'], self.snapshot
        prefs, target = block['tolerances'], block['target']
        stage = phase['stage']
        factor = block['speed'] / 100
        arm_caps = [cap * factor for cap in self.robot.limits[phase['kind']]]
        grip_caps = [cap * factor for cap in self.robot.limits['gripper']]
        if block.get('speeds'):
            if block.get('only') == 'gripper':
                grip_caps = block['speeds']
            else:
                arm_caps = block['speeds']
        arm_done = stage == 'gripper' or self._arm_arrived(phase)
        grip_done = stage == 'arm' or self._grip_arrived(motion, phase, now)
        timed_done = block['timing'] != 'duration' or now - phase['began'] >= phase['duration']
        if arm_done and grip_done and timed_done:
            self._halt_phase(phase)
            if phase['arrived_at'] is None:
                phase['arrived_at'] = self.clock()
                return
            if self._feedback_time(phase) <= phase['arrived_at']:
                return
            if stage == 'arm' and not block.get('only'):
                phase['stage'] = 'gripper'
                phase['began'] = now
                phase['duration'] = phase['grip_duration']
                phase['reference'] = copy.deepcopy(snapshot)
                phase['progress'] = [now] * 2
                phase['arrived_at'] = None
                return
            if now - phase['arrived_at'] >= phase['dwell']:
                self._advance(motion)
            return
        else:
            phase['arrived_at'] = None
        if not arm_done:
            key = 'joints' if phase['kind'] == 'joint' else 'cartesian'
            threshold = 0.1 if key == 'joints' else 0.5
            if any(abs(difference(a, b) if key == 'joints' or i >= 3 else a - b) > threshold for i, (a, b) in enumerate(zip(snapshot[key], phase['reference'][key]))):
                phase['reference'] = copy.deepcopy(snapshot)
                phase['arm_progress'] = now
            active_caps = [cap for index, cap in enumerate(arm_caps) if abs(difference(target[key][index], snapshot[key][index]) if key == 'joints' or index >= 3 else target[key][index] - snapshot[key][index]) > (prefs['joint'] if key == 'joints' else prefs['position'] if index < 3 else prefs['orientation'])]
            slow_progress_window = 2 * threshold / min(active_caps) if active_caps else 0
            if now - phase.get('arm_progress', phase['began']) > max(3.0, slow_progress_window, phase['duration'] if block['timing'] == 'duration' else 0):
                raise AppError('Arm motion is blocked or its target is unreachable.')
        expected_arm, expected_grip = self._minimums(phase['start'], block)
        if block.get('speeds'):
            if block.get('only') == 'gripper':
                expected_grip = max(abs(goal - actual) / cap for goal, actual, cap in zip(target['gripper'], phase['start']['gripper'], grip_caps))
            elif block.get('only') == 'joint':
                expected_arm = max(abs(difference(goal, actual)) / cap for goal, actual, cap in zip(target['joints'], phase['start']['joints'], arm_caps))
            else:
                expected_arm = max(abs(goal - actual) / cap for goal, actual, cap in zip(target['cartesian'][:3], phase['start']['cartesian'][:3], arm_caps[:3]))
                expected_arm = max(expected_arm, math.sqrt(sum(value * value for value in phase['rotation_delta'])) / min(arm_caps[3:]))
        expected = max(expected_arm, expected_grip) if stage == 'simultaneous' else expected_grip if stage == 'gripper' else expected_arm
        if now - phase['began'] > max(30, phase['duration'] * 2 + 10, expected * 2 + 10) and not (arm_done and grip_done):
            raise AppError('Movement timed out.')
        grip_velocity = [0.0, 0.0]
        if stage in ('gripper', 'simultaneous') and not grip_done:
            grip_velocity = self._servo(snapshot['gripper'], phase['start']['gripper'], target['gripper'], grip_caps, prefs['gripper'], phase, now)
            for axis in phase['accepted']:
                grip_velocity[axis] = 0
        if phase['kind'] == 'gripper':
            self._send_phase(phase, gripper=grip_velocity)
            return
        if phase['kind'] == 'joint':
            arm_velocity = [0.0] * len(arm_caps) if arm_done else self._servo(snapshot['joints'], phase['start']['joints'], target['joints'], arm_caps, prefs['joint'], phase, now, True)
            self._send_phase(phase, joints=arm_velocity, gripper=grip_velocity)
        else:
            if arm_done:
                arm_velocity = [0.0] * 6
            else:
                timed = block['timing'] == 'duration'
                blend, rate = profile(now - phase['began'], phase['duration']) if timed else (1, 0)
                projected = self._project_values(phase, 'cartesian', now)
                current_rotation = rotation(projected[3:])
                desired_rotation = multiply(phase['rotation_start'], exponential([value * blend for value in phase['rotation_delta']]))
                error_rotation = rotation_vector(multiply(transpose(current_rotation), desired_rotation))
                angular_feedforward = rotate(multiply(transpose(current_rotation), phase['rotation_start']), [value * rate for value in phase['rotation_delta']])
                translation = self._servo(snapshot['cartesian'][:3], phase['start']['cartesian'][:3], target['cartesian'][:3], arm_caps[:3], prefs['position'], phase, now)
                orientation = angular_feedforward if timed and now - phase['began'] < phase['duration'] else [error / phase['response'] for error in error_rotation]
                arm_velocity = bounded(translation, arm_caps[:3], min(self.robot.limits['cartesian'][:3])) + bounded(orientation, arm_caps[3:], min(self.robot.limits['cartesian'][3:]))
            self._send_phase(phase, cartesian=arm_velocity, gripper=grip_velocity)

    def _perform_stop(self, handover=False):
        if self.pending_stop and self.robot:
            try:
                self.robot.stop(handover=handover)
            finally:
                if self.pending_interruption:
                    try:
                        self.diagnostic_log = self.storage.record_diagnostic(self.pending_interruption, 'interruption')
                        self.diagnostic_error = ''
                    except Exception as error:
                        self.diagnostic_error = str(error)
                    self.pending_interruption = None
            self.pending_stop = False

    def _motion_context(self, motion):
        if not motion:
            return None
        phase = motion.get('phase', {})
        block = phase.get('block')
        if block is None and motion.get('blocks'):
            block = motion['blocks'][motion.get('index', 0)]
        return {'kind': motion['kind'], 'step': motion.get('index', 0) + 1, 'total': len(motion.get('blocks', [None])), 'preset': phase.get('preset', motion.get('preset')), 'group': motion.get('group'), 'phase': phase.get('stage'), 'block': copy.deepcopy(block)}

    def _record_fault(self, reason, snapshot, motion=None):
        key = (snapshot.get('serial'), tuple(snapshot.get('fault_reasons', [])))
        if key == self.fault_key:
            return
        self.fault_key = key
        context = self._motion_context(self.operation if motion is None else motion)
        try:
            collect = getattr(self.robot, 'fault_diagnostics', None)
            # Error-log reads can take seconds. Keep streaming an active motion
            # and record its feedback without making extra blocking SDK calls.
            diagnostic = collect(snapshot) if collect and not self.operation else {'snapshot': copy.deepcopy(snapshot)}
            self.diagnostic_log = self.storage.record_diagnostic({'reason': reason, 'motion': context, **diagnostic})
            self.diagnostic_error = ''
        except Exception as error:
            self.diagnostic_error = str(error)

    def tick(self):
        with self.lock:
            now = self.clock()
            try:
                if self.robot is None:
                    if now < self.next_connect:
                        return
                    self.robot = self.factory()
                    initial = self.robot.connect()
                    self._bind_identity()
                    if isinstance(initial, dict):
                        self._validate_snapshot_identity(initial)
                    self.connected = True
                    self.next_read = 0
                    self.status, self.message = 'Ready', 'Connected.'
                if now >= self.next_read or self.pending_stop:
                    snapshot = self.robot.read(self._stream if self.operation and not self.pending_stop else None)
                    self._validate_snapshot_identity(snapshot)
                    self.snapshot = snapshot
                    self.connected = True
                    self._perform_stop(handover=bool(snapshot.get('joystick')))
                    self.next_read = self.clock() + (0.025 if self.operation else 0.05)
                    fault = snapshot.get('fault')
                    self.ready = not bool(snapshot.get('joystick'))
                    if not fault and self.fault_key is not None:
                        self.fault_key = None
                    if snapshot.get('joystick'):
                        reason = '; '.join(snapshot.get('fault_reasons', [])) or 'Robot protection is active.'
                        if fault:
                            self._record_fault(reason, snapshot)
                        else:
                            self.fault_key = None
                        if self.operation:
                            self._cancel('Physical joystick took control.')
                            self._perform_stop(handover=True)
                        self.status = 'Joystick'
                        self.message = 'Physical joystick has control.'
                        return
                    if fault:
                        reason = '; '.join(snapshot.get('fault_reasons', [])) or 'Robot protection is active.'
                        self._record_fault(reason, snapshot)
                    if not self.operation:
                        self.status = 'Warning' if fault else 'Error' if self.error else 'Ready'
                        if not self.error and self.message in ('Physical joystick has control.', 'Connecting to USB.'):
                            self.message = 'Ready for a new command.'
                if self.operation:
                    self._stream()
                self._perform_stop()
            except JoystickOverride:
                self.ready = False
                self._cancel('Physical joystick took control.')
                try:
                    self._perform_stop(handover=True)
                except Exception:
                    pass
                self.status, self.message = 'Joystick', 'Physical joystick has control.'
                self.next_read = self.clock()
            except AppError as error:
                self._cancel(str(error), True)
                try:
                    self._perform_stop()
                except Exception:
                    self.ready = False
                self.next_read = self.clock()
            except (NativeError, OSError, RuntimeError, ValueError) as error:
                feedback = getattr(self.robot, 'previous', None)
                if isinstance(error, NativeError) and isinstance(feedback, dict) and feedback.get('fault'):
                    self._record_fault(str(error), feedback)
                self._cancel(str(error), True)
                self.connected = self.ready = False
                self.status = 'Reconnecting'
                self.next_connect = self.clock() + 0.8
                if self.robot:
                    try:
                        self.robot.close()
                    except Exception:
                        pass
                self.robot = None
                self.snapshot = None

    def _loop(self):
        while not self.shutdown.is_set():
            self.tick()
            self.shutdown.wait(0.003)

    def close(self):
        self.shutdown.set()
        if self.thread:
            self.thread.join(timeout=5)
        with self.lock:
            self.operation = None
            if self.robot:
                try:
                    self.robot.close()
                finally:
                    self.robot = None
