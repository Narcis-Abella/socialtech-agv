"""Checks of lugares (the named places of a map, <map>/places.yaml): no ROS, no board. pytest ops/tablet/test_lugares.py"""
import pytest

import lugares


def test_guardar_y_leer_ida_y_vuelta(tmp_path):
    assert lugares.leer(tmp_path) == []
    lugares.guardar(tmp_path, "Cafetería", 1.5, -2.25, 0.5)
    out = lugares.guardar(tmp_path, "Aula 3", -3.0, 4.0, -3.1)
    assert out == lugares.leer(tmp_path)
    assert out == [{"nombre": "Cafetería", "x": 1.5, "y": -2.25, "yaw": 0.5},
                   {"nombre": "Aula 3", "x": -3.0, "y": 4.0, "yaw": -3.1}]


def test_lugar_sin_orientacion(tmp_path):
    """A place put by tapping the plan: no yaw chosen, the chair arrives facing the way it came."""
    lugares.guardar(tmp_path, "Puerta", 1.5, -2.25)
    assert (tmp_path / "places.yaml").read_text() == '- {name: "Puerta", x: 1.5, y: -2.25}\n'
    assert lugares.leer(tmp_path) == [{"nombre": "Puerta", "x": 1.5, "y": -2.25, "yaw": None}]


def test_comillas_y_dos_puntos_en_el_nombre(tmp_path):
    lugares.guardar(tmp_path, 'Sala "B": planta 1', 0.0, 0.0, 0.0)
    assert lugares.leer(tmp_path)[0]["nombre"] == 'Sala "B": planta 1'


def test_validar_quita_espacios_sobrantes():
    assert lugares.validar_nombre("  Recepción  ", []) == "Recepción"


def test_validar_rechaza_vacio_largo_salto_repetido():
    with pytest.raises(ValueError, match="nombre"):
        lugares.validar_nombre("   ", [])
    with pytest.raises(ValueError, match="40"):
        lugares.validar_nombre("x" * 41, [])
    with pytest.raises(ValueError):
        lugares.validar_nombre("Aula\n3", [])
    with pytest.raises(ValueError, match="Ya hay"):
        lugares.validar_nombre("aula 3", ["Aula 3"])


def test_guardar_repetido_no_escribe(tmp_path):
    lugares.guardar(tmp_path, "Aula 3", 0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        lugares.guardar(tmp_path, "AULA 3", 1.0, 1.0, 0.0)
    assert len(lugares.leer(tmp_path)) == 1


def test_borrar_lugar(tmp_path):
    lugares.guardar(tmp_path, "Aula 3", 0.0, 0.0, 0.0)
    lugares.guardar(tmp_path, "Baños", 1.0, 0.0, 0.0)
    assert [p["nombre"] for p in lugares.borrar(tmp_path, "Aula 3")] == ["Baños"]


def test_borrar_lugar_que_no_existe(tmp_path):
    with pytest.raises(ValueError):
        lugares.borrar(tmp_path, "Nada")


def test_escritura_atomica(tmp_path):
    lugares.guardar(tmp_path, "Aula 3", 0.0, 0.0, 0.0)
    assert sorted(p.name for p in tmp_path.iterdir()) == ["places.yaml"]
