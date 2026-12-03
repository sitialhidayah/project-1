"""Fungsi murni (tanpa ROS) supaya bisa dites di luar Gazebo."""
import math
from . import layout as L


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clip(x, lo, hi):
    return max(lo, min(hi, x))


def goto_cmd(x, y, yaw, tx, ty, vmax, kp=2.0, wmax=1.5, slow=True):
    """Line-of-sight: arahkan haluan ke titik target. Return (v, wz)."""
    dist = math.hypot(tx - x, ty - y)
    err = wrap(math.atan2(ty - y, tx - x) - yaw)
    wz = clip(kp * err, -wmax, wmax)
    v = vmax * max(0.0, math.cos(err)) ** 3 if abs(err) < 1.2 else 0.0
    if slow:
        v = min(v, 0.15 + 0.6 * dist)   # melambat saat dekat target
    return v, wz


def follow_cmd(path, idx, x, y, yaw, vmax, look=0.8, slow_end=False):
    """Pure pursuit: kejar titik `look` meter di depan pada jalur.

    Return (v, wz, idx_baru, titik_kejar, jarak_ke_ujung_jalur)."""
    n = len(path)
    best, bd = idx, math.hypot(path[idx][0] - x, path[idx][1] - y)
    for k in range(idx, min(n, idx + 60)):
        d = math.hypot(path[k][0] - x, path[k][1] - y)
        if d < bd:
            best, bd = k, d
    idx = best
    k, acc = idx, 0.0
    while k < n - 1 and acc < look:
        acc += math.hypot(path[k + 1][0] - path[k][0], path[k + 1][1] - path[k][1])
        k += 1
    tx, ty = path[k]
    dgoal = math.hypot(path[-1][0] - x, path[-1][1] - y)
    v, wz = goto_cmd(x, y, yaw, tx, ty, vmax, slow=False)
    if slow_end:
        v = min(v, 0.15 + 0.6 * dgoal)
    return v, wz, idx, (tx, ty), dgoal


def _perimeter(cx, cy, length, width, step):
    n, m = max(1, int(length / step)), max(1, int(width / step))
    pts = []
    for i in range(n + 1):
        u = cx - length / 2 + length * i / n
        pts += [(u, cy - width / 2), (u, cy + width / 2)]
    for j in range(m + 1):
        w = cy - width / 2 + width * j / m
        pts += [(cx - length / 2, w), (cx + length / 2, w)]
    return pts


def hull_points(x, y, yaw, step=0.1):
    """Titik-titik keliling robot (sasis + 2 roda) dalam koordinat map."""
    local = _perimeter(0, 0, L.CHASSIS_L, L.CHASSIS_W, step)
    for sgn in (1, -1):
        local += _perimeter(0, sgn * L.WHEEL_Y, 2 * L.WHEEL_R, L.WHEEL_W, 0.05)
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * u - s * w, y + s * u + c * w) for u, w in local]


def dist_circle(pts, c, r):
    return min(math.hypot(px - c[0], py - c[1]) for px, py in pts) - r


def dist_square(pts, c, half):
    best = 1e9
    for px, py in pts:
        dx = max(abs(px - c[0]) - half, 0.0)
        dy = max(abs(py - c[1]) - half, 0.0)
        best = min(best, math.hypot(dx, dy))
    return best


def seg_intersect(p1, p2, q1, q2):
    def ccw(a, b, c):
        return (c[1] - a[1]) * (b[0] - a[0]) - (b[1] - a[1]) * (c[0] - a[0])
    d1, d2 = ccw(p1, p2, q1), ccw(p1, p2, q2)
    d3, d4 = ccw(q1, q2, p1), ccw(q1, q2, p2)
    return (d1 * d2 < 0) and (d3 * d4 < 0)
