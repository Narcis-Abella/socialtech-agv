"""Checks of gate_core (no ROS): pytest src/interface/socialtech_tablet/test/test_gate_core.py"""
import gate_core


def test_gate_pasa_sin_parada():
    g = gate_core.Gate()
    g.on_alive(0.0)
    assert g.on_cmd(0.1, (0.4, -0.2)) == (0.4, -0.2)
    assert not g.parada and g.motivo == ""
    assert g.tick(0.2) is False


def test_gate_tablet_para_y_solo_suelta_con_false():
    g = gate_core.Gate()
    g.on_alive(0.0)
    g.on_stop(0.1, True)
    assert g.parada and g.motivo == "tablet"
    assert g.on_cmd(0.2, (0.5, 0.0)) == (0.0, 0.0)
    assert g.tick(0.25) is True
    g.on_alive(0.3)
    assert g.parada                                   # being alive does not release it
    g.on_stop(0.4, False)
    assert not g.parada
    assert g.on_cmd(0.5, (0.5, 0.0)) == (0.5, 0.0)


def test_gate_sin_bridge_para_si_hay_velocidad():
    g = gate_core.Gate(alive_timeout_s=1.0)
    g.on_alive(0.0)
    assert g.on_cmd(0.9, (0.3, 0.0)) == (0.3, 0.0)
    assert g.on_cmd(1.2, (0.3, 0.0)) == (0.0, 0.0)
    assert g.parada and g.motivo == "sin_bridge"
    g.on_alive(1.5)
    assert g.parada                                   # the bridge coming back does not release it either
    g.on_stop(1.6, False)
    assert not g.parada


def test_gate_sin_bridge_no_para_quieta():
    g = gate_core.Gate(alive_timeout_s=1.0)
    g.on_alive(0.0)
    assert g.on_cmd(5.0, (0.0, 0.0)) == (0.0, 0.0)
    assert not g.parada


def test_gate_sin_bridge_lo_detecta_el_tick():
    g = gate_core.Gate(alive_timeout_s=1.0)
    g.on_alive(0.0)
    g.on_cmd(0.5, (0.3, 0.0))
    assert g.tick(1.3) is True                        # nothing new arrived on the input, the last command was moving
    assert g.motivo == "sin_bridge"


def test_gate_require_alive_false_nunca_para_por_bridge():
    g = gate_core.Gate(require_alive=False)
    assert g.on_cmd(100.0, (0.4, 0.1)) == (0.4, 0.1)
    assert g.tick(200.0) is False
    g.on_stop(201.0, True)
    assert g.on_cmd(202.0, (0.4, 0.1)) == (0.0, 0.0)
