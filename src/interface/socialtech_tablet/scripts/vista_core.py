"""vista_mapeo's logic without ROS: one FAST-LIO2 scan to the cells the tablet draws while a recording is under way (the live view).

FAST-LIO2's world frame is the IMU's orientation when it started, not the floor's: nivel() turns the mean acceleration of the still phase (gravity, pointing up
in the reading) into the rotation that makes it vertical. celdas() levels the scan's points, measures their height from the floor (the IMU is altura_sensor
above it at the start, as sensor_height_m of the maps) and keeps the cells of 5 cm with a point in the wall band (0.10-1.80 m, the band of the 2D map that
ops/make_map.sh draws) or on the floor (within 5 cm of it). Cells are their lower-left corner in whole centimetres."""
import math

import numpy as np

CELDA_M = 0.05
PARED_Z = (0.10, 1.80)
SUELO_TOL_M = 0.05
_POR_M = round(1 / CELDA_M)
_EPS = 1e-6           # a point levelled onto a cell border by rounding (1.9999999 m) stays in the cell it is on


def nivel(acc):
    """The smallest rotation taking the direction of acc (the IMU's mean acceleration at rest) to +z."""
    a = np.asarray(acc, dtype=float)
    a = a / np.linalg.norm(a)
    v, c = np.cross(a, [0.0, 0.0, 1.0]), a[2]
    s = np.linalg.norm(v)
    if s < 1e-12:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    k = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
    return np.eye(3) + k + k @ k * ((1 - c) / s ** 2)


def celdas(xyz, R, altura_sensor):
    """-> (pared, suelo): the cells [x_cm, y_cm] of the scan's points (N x 3, world frame) in the wall band and on the floor; no repeats, sorted."""
    p = np.asarray(xyz, dtype=float).reshape(-1, 3)
    p = p[~np.isnan(p).any(axis=1)] @ np.asarray(R).T
    z = p[:, 2] + altura_sensor
    c = (np.floor(p[:, :2] * _POR_M + _EPS) * round(CELDA_M * 100)).astype(int)
    pared = c[(z >= PARED_Z[0]) & (z <= PARED_Z[1])]
    suelo = c[np.abs(z) < SUELO_TOL_M]
    return np.unique(pared, axis=0).tolist(), np.unique(suelo, axis=0).tolist()


def pose_plana(pos, quat_xyzw, R):
    """FAST-LIO2's pose (position, quaternion x y z w) levelled and seen from above: {"x", "y", "yaw"} in metres and radians."""
    x, y, z, w = quat_xyzw
    adelante = np.array([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)])     # the body's x axis in the world
    p, f = np.asarray(R) @ np.asarray(pos, dtype=float), np.asarray(R) @ adelante
    return {"x": float(p[0]), "y": float(p[1]), "yaw": math.atan2(f[1], f[0])}
