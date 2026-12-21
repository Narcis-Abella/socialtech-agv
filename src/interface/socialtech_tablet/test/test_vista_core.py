"""Checks of vista_core (no ROS): pytest src/interface/socialtech_tablet/test/test_vista_core.py"""
import math

import numpy as np

import vista_core as vc


def test_nivel_vertical_es_identidad():
    assert np.allclose(vc.nivel([0.0, 0.0, 9.8]), np.eye(3))


def test_nivel_inclinado_pone_la_gravedad_vertical():
    a = math.radians(10)
    acc = np.array([math.sin(a), 0.0, math.cos(a)]) * 1.02          # the Mid-360 reports g units: only the direction counts
    R = vc.nivel(acc)
    assert np.allclose(R @ acc / np.linalg.norm(acc), [0, 0, 1], atol=1e-9)
    assert np.allclose(R @ R.T, np.eye(3))
    assert math.isclose(np.linalg.det(R), 1.0)


def test_celdas_franjas():
    h, R = 0.5, np.eye(3)
    assert vc.celdas(np.array([[1.02, -0.51, 1.0 - h]]), R, h) == ([[100, -55]], [])
    assert vc.celdas(np.array([[0.0, 0.0, 0.02 - h]]), R, h) == ([], [[0, 0]])
    for z in (2.0, -0.3, 0.07):
        assert vc.celdas(np.array([[0.3, 0.3, z - h]]), R, h) == ([], [])


def test_celdas_sin_repetir():
    pared, _ = vc.celdas(np.array([[1.01, 1.01, 0.5], [1.04, 1.03, 0.6], [2.0, 1.0, 0.5]]), np.eye(3), 0.5)
    assert pared == [[100, 100], [200, 100]]


def test_celdas_vacio_y_nan():
    assert vc.celdas(np.zeros((0, 3)), np.eye(3), 0.5) == ([], [])
    assert vc.celdas(np.array([[np.nan, 0.0, 0.5], [1.0, 1.0, 0.5]]), np.eye(3), 0.5) == ([[100, 100]], [])


def test_celdas_nivela_antes_de_cortar():
    """A sensor pitched 10 degrees: a wall point straight ahead at sensor height must still land in the wall band once levelled."""
    a = math.radians(10)
    R = vc.nivel([math.sin(a), 0.0, math.cos(a)])
    p_nivelado = np.array([2.0, 0.0, 0.0])                           # 2 m ahead at the sensor's height: 0.5 m above the floor
    p_sensor = R.T @ p_nivelado                                       # where the tilted sensor sees it
    assert vc.celdas(p_sensor[None, :], R, 0.5) == ([[200, 0]], [])


def test_pose_plana_rumbo():
    q90 = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    assert math.isclose(vc.pose_plana((1.0, 2.0, 0.3), q90, np.eye(3))["yaw"], math.pi / 2)
    a = math.radians(10)
    R = vc.nivel([math.sin(a), 0.0, math.cos(a)])
    quieta = vc.pose_plana((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), R)
    assert math.isclose(quieta["x"], 0.0, abs_tol=1e-12) and math.isclose(quieta["y"], 0.0, abs_tol=1e-12)
    assert math.isclose(quieta["yaw"], 0.0, abs_tol=1e-9)
