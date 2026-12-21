"""Checks of bridge_core (no ROS): pytest src/interface/socialtech_tablet/test/test_bridge_core.py"""
import json
import math

import pytest

import bridge_core as bc


def sup(state, reason="r"):
    return json.dumps({"state": state, "reason": reason, "hold": state not in ("MONITOR", "VERIFYING"), "last_reloc": {}})


def test_ubicacion_mapea_los_cinco_estados():
    assert bc.ubicacion(sup("MONITOR", "confirmed")) == ("ok", "confirmed")
    assert bc.ubicacion(sup("VERIFYING")) == ("ok", "r")
    assert bc.ubicacion(sup("CONFIRMING", "startup")) == ("ubicandose", "startup")
    assert bc.ubicacion(sup("RELOCALIZING", "gn_lost")) == ("ubicandose", "gn_lost")
    assert bc.ubicacion(sup("FAILED", "needs_operator:reloc_timeout")) == ("perdida", "needs_operator:reloc_timeout")


def test_ubicacion_json_roto():
    assert bc.ubicacion(None) == ("desconocida", "")
    assert bc.ubicacion("{not json") == ("desconocida", "")
    assert bc.ubicacion(json.dumps({"state": "SOMETHING_NEW"})) == ("desconocida", "")


def test_quaternion_de_pi_medios():
    x, y, z, w = bc.yaw_a_quaternion(math.pi / 2)
    assert (x, y) == (0.0, 0.0)
    assert z == pytest.approx(0.70710678) and w == pytest.approx(0.70710678)


def test_diezmar_conserva_extremos_y_limite():
    pts = [(float(i), 0.0) for i in range(1000)]
    out = bc.diezmar(pts, maximo=100)
    assert len(out) <= 100
    assert out[0] == [0.0, 0.0] and out[-1] == [999.0, 0.0]
    assert bc.diezmar([(1.0, 2.0)]) == [[1.0, 2.0]]
    assert bc.diezmar([]) == []


def test_viaje_pasa_a_esperando_y_vuelve():
    v = bc.Viaje()
    assert v.estado() is None
    v.empezar(0.0)
    v.feedback(0.5, 10.0, 20.0, 0)
    assert v.estado() == {"estado": "en_camino", "metros_restantes": 10.0, "segundos_restantes": 20.0}
    v.feedback(2.0, 10.0, 20.0, 0)
    assert v.estado()["estado"] == "en_camino"            # 1.5 s without progress: not yet
    v.feedback(3.6, 9.98, 20.0, 0)
    assert v.estado()["estado"] == "esperando"            # 3.1 s and only 2 cm less
    v.feedback(4.0, 9.5, 19.0, 0)
    assert v.estado()["estado"] == "en_camino"
    v.feedback(4.2, 9.4, 19.0, 1)
    assert v.estado()["estado"] == "esperando"            # a recovery behaviour started


def test_viaje_llegado_y_fallido():
    v = bc.Viaje()
    v.empezar(0.0)
    v.terminar(5.0, True)
    assert v.estado() == {"estado": "llegado", "metros_restantes": 0.0, "segundos_restantes": 0.0}
    v.empezar(6.0)
    v.feedback(6.5, 3.0, 6.0, 0)
    v.terminar(7.0, False)
    assert v.estado()["estado"] == "fallido"
    v.cancelar()
    assert v.estado() is None


def test_viaje_activo():
    v = bc.Viaje()
    assert not v.activo
    v.empezar(0.0)
    assert v.activo
    v.terminar(1.0, True)
    assert not v.activo
