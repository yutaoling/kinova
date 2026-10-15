import math


def difference(target, actual):
    return (target - actual + 180.0) % 360.0 - 180.0


def transpose(matrix):
    return [list(row) for row in zip(*matrix)]


def multiply(first, second):
    return [[sum(a * b for a, b in zip(row, column)) for column in zip(*second)] for row in first]


def rotate(matrix, values):
    return [sum(a * b for a, b in zip(row, values)) for row in matrix]


def rotation(angles):
    x, y, z = [math.radians(value) for value in angles]
    sx, cx, sy, cy, sz, cz = math.sin(x), math.cos(x), math.sin(y), math.cos(y), math.sin(z), math.cos(z)
    return [[cy * cz, -cy * sz, sy], [sx * sy * cz + cx * sz, -sx * sy * sz + cx * cz, -sx * cy], [-cx * sy * cz + sx * sz, cx * sy * sz + sx * cz, cx * cy]]


def rotation_angles(matrix):
    middle = math.asin(max(-1.0, min(1.0, matrix[0][2])))
    if abs(math.cos(middle)) > 1e-8:
        first = math.atan2(-matrix[1][2], matrix[2][2])
        last = math.atan2(-matrix[0][1], matrix[0][0])
    else:
        first = math.atan2(matrix[2][1], matrix[1][1])
        last = 0.0
    return [math.degrees(value) for value in (first, middle, last)]


def rotation_vector(matrix):
    angle = math.acos(max(-1.0, min(1.0, (sum(matrix[i][i] for i in range(3)) - 1) / 2)))
    skew = [matrix[2][1] - matrix[1][2], matrix[0][2] - matrix[2][0], matrix[1][0] - matrix[0][1]]
    if angle < 1e-7:
        return [math.degrees(value / 2) for value in skew]
    if math.pi - angle < 1e-5:
        axis = [math.sqrt(max(0, (matrix[i][i] + 1) / 2)) for i in range(3)]
        dominant = max(range(3), key=lambda i: axis[i])
        for i in range(3):
            if i != dominant and matrix[dominant][i] + matrix[i][dominant] < 0:
                axis[i] = -axis[i]
        length = math.sqrt(sum(value * value for value in axis)) or 1
        return [value / length * math.degrees(angle) for value in axis]
    return [value * math.degrees(angle) / (2 * math.sin(angle)) for value in skew]


def exponential(values):
    length = math.sqrt(sum(value * value for value in values))
    if length < 1e-9:
        return [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    x, y, z = [value / length for value in values]
    sine, cosine = math.sin(math.radians(length)), math.cos(math.radians(length))
    one = 1 - cosine
    return [[cosine + x*x*one, x*y*one - z*sine, x*z*one + y*sine], [y*x*one + z*sine, cosine + y*y*one, y*z*one - x*sine], [z*x*one - y*sine, z*y*one + x*sine, cosine + z*z*one]]


def bounded(values, limits, norm_limit=None):
    scale = max([1.0] + [abs(value) / cap for value, cap in zip(values, limits)])
    if norm_limit:
        scale = max(scale, math.sqrt(sum(value * value for value in values)) / norm_limit)
    return [value / scale for value in values]


def profile(elapsed, duration):
    fraction = min(1.0, max(0.0, elapsed / duration))
    return fraction, 1.0 / duration if 0 <= elapsed < duration else 0.0


def jog_cartesian(values, angles, reference):
    matrix = rotation(angles)
    translation, orientation = list(values[:3]), list(values[3:])
    if reference == 'tool':
        translation = rotate(matrix, translation)
    elif reference == 'base':
        orientation = rotate(transpose(matrix), orientation)
    return translation + orientation
