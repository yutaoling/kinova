import json
import math
import os
import re
import stat
import tempfile
import threading
from datetime import datetime, timezone
from pathlib import Path


class AppError(RuntimeError):
    def __init__(self, message, status=400, details=None):
        super().__init__(message)
        self.status = status
        self.details = dict(details or {})


def number(value, label, minimum=None, maximum=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise AppError(label + ' must be a finite number.')
    value = float(value)
    if minimum is not None and value < minimum:
        raise AppError(label + ' is below its minimum.')
    if maximum is not None and value > maximum:
        raise AppError(label + ' exceeds its maximum.')
    return value


def vector(value, count, label, minimum=None, maximum=None):
    if not isinstance(value, list) or len(value) != count:
        raise AppError('%s requires %d values.' % (label, count))
    return [number(item, label, minimum, maximum) for item in value]


def name(value):
    if not isinstance(value, str):
        raise AppError('A name is required.')
    value = value.removesuffix('.json').strip()
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9 _-]{0,63}', value):
        raise AppError('Use an English name with letters, numbers, spaces, underscores or hyphens.')
    return value


DEFAULT_TOLERANCES = {'joint': 1.0, 'position': 2.0, 'orientation': 1.0, 'gripper': 20.0, 'grip': 340.0, 'settle': 0.5}


def tolerances(value=None):
    result = dict(DEFAULT_TOLERANCES)
    if value is None:
        return result
    if not isinstance(value, dict) or any(key not in result for key in value):
        raise AppError('Invalid tolerance settings.')
    bounds = {'joint': (0.01, 20), 'position': (0.01, 100), 'orientation': (0.01, 20), 'gripper': (0, 6800), 'grip': (0, 6800), 'settle': (0.1, 5)}
    for key, item in value.items():
        result[key] = number(item, key + ' tolerance', *bounds[key])
    return result


def position(value):
    if not isinstance(value, dict):
        raise AppError('Invalid position file.')
    joints = value.get('joints')
    if not isinstance(joints, list) or len(joints) not in (4, 6, 7):
        raise AppError('Invalid joint count in position file.')
    return {'name': name(value.get('name')), 'joints': vector(joints, len(joints), 'Joints', -10000, 10000), 'cartesian': vector(value.get('cartesian'), 6, 'Cartesian position', -10000, 10000), 'gripper': vector(value.get('gripper'), 2, 'Gripper position'), 'serial': str(value.get('serial', ''))[:80], 'model': str(value.get('model', ''))[:80], 'motion': 'joint'}


def steps(value):
    if not isinstance(value, list) or len(value) > 500:
        raise AppError('A flow supports up to 500 blocks.')
    result = []
    for block in value:
        if not isinstance(block, dict):
            raise AppError('Invalid flow block.')
        dwell = number(block.get('dwell', 0), 'Dwell time', 0, 86400)
        if block.get('preset'):
            if block['preset'] not in ('home', 'retract'):
                raise AppError('Invalid native preset.')
            result.append({'preset': block['preset'], 'dwell': dwell})
            continue
        mode = block.get('motion', 'joint')
        order = block.get('order', 'sequential')
        timing = block.get('timing', 'speed')
        if mode not in ('joint', 'cartesian') or order not in ('sequential', 'simultaneous') or timing not in ('speed', 'duration'):
            raise AppError('Invalid motion settings.')
        result.append({'position': name(block.get('position')), 'motion': mode, 'order': order, 'timing': timing, 'speed': number(block.get('speed', 100), 'Speed percentage', 0.1, 100), 'duration': number(block.get('duration', 3), 'Movement duration', 0.01, 86400), 'dwell': dwell, 'tolerances': tolerances(block.get('tolerances'))})
    return result


class Storage:
    def __init__(self, root):
        self.root = Path(root).resolve()
        self.lock = threading.RLock()
        for kind in ('positions', 'flows'):
            (self.root / kind).mkdir(parents=True, exist_ok=True)
            self._directory(kind)

    def _directory(self, kind):
        if kind not in ('positions', 'flows'):
            raise AppError('Invalid storage kind.')
        directory = self.root / kind
        if directory.is_symlink() or not directory.is_dir() or directory.resolve() != directory:
            raise AppError('Invalid storage directory.')
        return directory

    def path(self, kind, label, existing=False):
        if not isinstance(existing, bool):
            raise AppError('Existing must be true or false.')
        label = name(label)
        directory = self._directory(kind)
        matched = None
        for item in directory.glob('*.json'):
            if item.stem.casefold() == label.casefold():
                if item.is_symlink() or not item.is_file():
                    raise AppError('Invalid storage file.')
                if matched is not None:
                    raise AppError('Multiple files use the name ' + label + '.')
                matched = item
        if matched is not None:
            return matched
        if existing:
            raise AppError(label + ' was not found.', 404)
        return directory / (label + '.json')

    def _bytes(self, path):
        self._directory(path.parent.name)
        try:
            descriptor = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
            with os.fdopen(descriptor, 'rb') as stream:
                metadata = os.fstat(stream.fileno())
                if not stat.S_ISREG(metadata.st_mode):
                    raise AppError('Invalid storage file.')
                if metadata.st_size > 1048576:
                    raise AppError('Storage file is too large.')
                data = stream.read(1048577)
                if len(data) > 1048576:
                    raise AppError('Storage file is too large.')
                return data
        except OSError as error:
            raise AppError('Cannot read ' + path.name + '.') from error

    def _raw(self, kind, path):
        try:
            data = json.loads(self._bytes(path))
        except (ValueError, UnicodeError) as error:
            raise AppError('Cannot read ' + path.name + '.') from error
        if not isinstance(data, dict):
            raise AppError('Invalid storage file: ' + path.name + '.')
        if kind == 'positions':
            position(dict(data, name=path.stem))
        else:
            steps(data.get('steps'))
        return data

    def _flow_files(self):
        result = []
        for path in sorted(self._directory('flows').glob('*.json'), key=lambda item: item.name.casefold()):
            try:
                name(path.stem)
                if path.is_symlink():
                    raise AppError('Invalid storage file.')
                result.append((path, self._raw('flows', path)))
            except AppError as error:
                raise AppError('Cannot inspect references in ' + path.name + ': ' + str(error)) from error
        return result

    def _references(self, files, label):
        return [path.stem for path, data in files if any(block.get('position', '').casefold() == label.casefold() for block in data['steps'] if not block.get('preset') and isinstance(block.get('position', ''), str))]

    def _stage(self, path, content):
        descriptor, temporary = tempfile.mkstemp(prefix='.save-', dir=path.parent)
        try:
            with os.fdopen(descriptor, 'wb') as stream:
                stream.write(content)
                stream.flush()
                os.fsync(stream.fileno())
        except BaseException:
            os.unlink(temporary)
            raise
        return temporary

    def _commit(self, changes):
        originals = {}
        staged = {}
        committed = []
        try:
            for path, data in changes.items():
                originals[path] = self._bytes(path) if path.exists() or path.is_symlink() else None
                if data is not None:
                    content = (json.dumps(data, indent=2, allow_nan=False, ensure_ascii=True) + '\n').encode('utf-8')
                    if len(content) > 1048576:
                        raise AppError('Storage file is too large.')
                    staged[path] = self._stage(path, content)
            for path, data in changes.items():
                self._directory(path.parent.name)
                if data is None:
                    path.unlink()
                else:
                    os.replace(staged[path], path)
                committed.append(path)
        except (OSError, ValueError, AppError) as error:
            failures = []
            for path in reversed(committed):
                try:
                    if originals[path] is None:
                        path.unlink()
                    else:
                        restore = self._stage(path, originals[path])
                        try:
                            os.replace(restore, path)
                        finally:
                            if os.path.exists(restore):
                                os.unlink(restore)
                except OSError:
                    failures.append(path.name)
            if failures:
                raise AppError('Data recovery failed for ' + ', '.join(failures) + '.', 500) from error
            if isinstance(error, AppError):
                raise
            raise AppError('Cannot update storage files.', 500) from error
        finally:
            for temporary in staged.values():
                if os.path.exists(temporary):
                    os.unlink(temporary)

    def read(self, kind, label):
        with self.lock:
            path = self.path(kind, label, True)
            data = self._raw(kind, path)
            if kind == 'positions':
                data = position(data)
            else:
                if not isinstance(data, dict):
                    raise AppError('Invalid flow file.')
                data = {'name': name(data.get('name')), 'steps': steps(data.get('steps'))}
            data['name'] = path.stem
            return data

    def save(self, kind, label, data, overwrite=False):
        if not isinstance(overwrite, bool):
            raise AppError('Overwrite must be true or false.')
        with self.lock:
            path = self.path(kind, label)
            if path.exists() and not overwrite:
                raise AppError(path.stem + ' already exists.', 409)
            data = dict(data, name=path.stem)
            data = position(data) if kind == 'positions' else {'name': path.stem, 'steps': steps(data.get('steps'))}
            data.update(schema='kinova.control.' + kind, schema_version=1, saved_at=datetime.now(timezone.utc).isoformat())
            handle, temporary = tempfile.mkstemp(prefix='.save-', dir=path.parent)
            try:
                with os.fdopen(handle, 'w', encoding='utf-8') as stream:
                    json.dump(data, stream, indent=2, allow_nan=False, ensure_ascii=True)
                    stream.write('\n')
                    stream.flush()
                    os.fsync(stream.fileno())
                if overwrite:
                    os.replace(temporary, path)
                else:
                    try:
                        os.link(temporary, path)
                    except FileExistsError as error:
                        raise AppError(path.stem + ' already exists.', 409) from error
            finally:
                if os.path.exists(temporary):
                    os.unlink(temporary)
            return {'name': path.stem, 'file': path.name}

    def rename(self, kind, label, new_label, overwrite=False):
        if not isinstance(overwrite, bool):
            raise AppError('Overwrite must be true or false.')
        new_label = name(new_label)
        with self.lock:
            source = self.path(kind, label, True)
            destination = self.path(kind, new_label)
            files = self._flow_files() if kind == 'positions' else []
            if destination != source and destination.exists() and not overwrite:
                references = self._references(files, destination.stem)
                raise AppError(destination.stem + ' already exists.', 409, {'exists': True, 'references': references})
            data = self._raw(kind, source)
            target = self._directory(kind) / (new_label + '.json')
            changes = {target: dict(data, name=new_label)}
            references = []
            if kind == 'positions':
                for path, flow in files:
                    changed = False
                    for block in flow['steps']:
                        if not block.get('preset') and isinstance(block.get('position'), str) and block['position'].casefold() == source.stem.casefold():
                            block['position'] = new_label
                            changed = True
                    if changed:
                        changes[path] = flow
                        references.append(path.stem)
            if destination != source and destination != target and destination.exists():
                changes[destination] = None
            if source != target:
                changes[source] = None
            self._commit(changes)
            return {'kind': kind, 'name': new_label, 'previous_name': source.stem, 'references': references}

    def delete(self, kind, label, force=False):
        if not isinstance(force, bool):
            raise AppError('Force must be true or false.')
        with self.lock:
            path = self.path(kind, label, True)
            references = self._references(self._flow_files(), path.stem) if kind == 'positions' else []
            if references and not force:
                raise AppError(path.stem + ' is used by saved sequences.', 409, {'references': references, 'requires_confirmation': True})
            self._bytes(path)
            try:
                path.unlink()
            except OSError as error:
                raise AppError('Cannot delete ' + path.name + '.', 500) from error
            return {'kind': kind, 'name': path.stem, 'deleted': True, 'references': references}

    def record_diagnostic(self, record, category='fault'):
        if category not in ('fault', 'interruption'):
            raise AppError('Invalid diagnostic category.')
        with self.lock:
            directory = self.root / 'diagnostics'
            directory.mkdir(exist_ok=True)
            if directory.is_symlink() or directory.resolve() != directory:
                raise AppError('Invalid diagnostics directory.')
            captured = datetime.now(timezone.utc)
            data = dict(record, captured_at=captured.isoformat())
            path = directory / (category + '_' + captured.strftime('%Y%m%dT%H%M%S_%fZ') + '.json')
            descriptor, temporary = tempfile.mkstemp(prefix='.' + category + '-', dir=directory)
            try:
                with os.fdopen(descriptor, 'w', encoding='utf-8') as stream:
                    json.dump(data, stream, indent=2, allow_nan=False, ensure_ascii=True)
                    stream.write('\n')
                    stream.flush()
                    os.fsync(stream.fileno())
                os.replace(temporary, path)
            finally:
                if os.path.exists(temporary):
                    os.unlink(temporary)
            return str(path)

    def library(self):
        result = {'positions': [], 'flows': [], 'errors': []}
        with self.lock:
            for kind in ('positions', 'flows'):
                for path in sorted((self.root / kind).glob('*.json'), key=lambda item: item.name.casefold()):
                    try:
                        data = self.read(kind, path.stem)
                        result[kind].append({'name': data['name'], 'file': path.name})
                    except (AppError, OSError):
                        result['errors'].append('Invalid ' + kind[:-1] + ' file: ' + path.name)
        return result

    def resolve(self, blocks):
        normalized = steps(blocks)
        with self.lock:
            return [dict(block, target=self.read('positions', block['position'])) if 'position' in block else block for block in normalized]
