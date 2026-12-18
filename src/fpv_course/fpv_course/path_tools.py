import math


def count_moves(cells):
    straight = diagonal = 0
    for (r1, c1), (r2, c2) in zip(cells, cells[1:]):
        if r1 != r2 and c1 != c2:
            diagonal += 1
        else:
            straight += 1
    return straight, diagonal


def line_is_free(blocked, a, b):
    steps = 2 * max(abs(b[0] - a[0]), abs(b[1] - a[1]))
    for i in range(steps + 1):
        t = i / steps if steps else 0.0
        row = round(a[0] + (b[0] - a[0]) * t)
        col = round(a[1] + (b[1] - a[1]) * t)
        if blocked[row, col]:
            return False
    return True


def shortcut(cells, blocked):
    if len(cells) < 3:
        return list(cells)
    result = [cells[0]]
    i = 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not line_is_free(blocked, cells[i], cells[j]):
            j -= 1
        result.append(cells[j])
        i = j
    return result


def smooth(cells, blocked):
    result = list(cells)
    while True:
        new = shortcut(result, blocked)
        if new == result:
            return result
        result = new


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def count_turns(points, min_angle_deg=1.0):
    turns = 0
    for a, b, c in zip(points, points[1:], points[2:]):
        heading_1 = math.atan2(b[1] - a[1], b[0] - a[0])
        heading_2 = math.atan2(c[1] - b[1], c[0] - b[0])
        angle = abs((heading_2 - heading_1 + math.pi) % (2 * math.pi) - math.pi)
        if math.degrees(angle) >= min_angle_deg:
            turns += 1
    return turns


def closest_on_segment(position, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    if length2 == 0:
        return a
    t = ((position[0] - a[0]) * dx + (position[1] - a[1]) * dy) / length2
    t = max(0.0, min(1.0, t))
    return (a[0] + t * dx, a[1] + t * dy)


def point_ahead(points, position, distance):
    segments = list(zip(points, points[1:]))
    nearest = min(range(len(segments)),
                  key=lambda i: math.dist(position, closest_on_segment(position, *segments[i])))
    start = closest_on_segment(position, *segments[nearest])
    remaining = distance
    for a, b in [(start, segments[nearest][1])] + segments[nearest + 1:]:
        length = math.dist(a, b)
        if length > 0 and length >= remaining:
            t = remaining / length
            return (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        remaining -= length
    return None
