"""Checks of mapas (the tablet server's view of ~/maps): no ROS, no board. pytest ops/tablet/test_mapas.py"""
import struct
import zlib

import pytest

import mapas

YAML = ("image: map.pgm\nmode: trinary\nresolution: 0.05\norigin: [-12.3, -4.5, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
        "# T_map_world (row-major; p_map = T p_ply):\n# [1.0, 0.0, 0.0, 0.1]\n# [0.0, 1.0, 0.0, 0.2]\n# [0.0, 0.0, 1.0, 0.0]\n# [0.0, 0.0, 0.0, 1.0]\n")


def pgm(w, h, fill=205):
    return b"P5\n%d %d\n255\n" % (w, h) + bytes([fill]) * (w * h)


def make_map(root, name, w=4, h=3):
    d = root / name
    d.mkdir(parents=True)
    (d / "map.yaml").write_text(YAML)
    (d / "map.pgm").write_bytes(pgm(w, h))
    return d


def test_listar_ignora_carpetas_sin_pgm(tmp_path):
    make_map(tmp_path, "Planta 0")
    (tmp_path / "a medias").mkdir()
    (tmp_path / "a medias" / "map.yaml").write_text(YAML)
    (tmp_path / ".borrado-viejo-20261101-100000").mkdir()
    out = mapas.listar(tmp_path)
    assert [m["nombre"] for m in out] == ["Planta 0"]
    m = out[0]
    assert (m["ancho"], m["alto"], m["resolucion"], m["origen"]) == (4, 3, 0.05, [-12.3, -4.5])
    assert len(m["fecha"]) == 10 and m["fecha"][4] == "-"
    assert m["lugares"] == []


def test_leer_yaml_con_bloque_t_map_world(tmp_path):
    p = tmp_path / "map.yaml"
    p.write_text(YAML)
    assert mapas.leer_yaml(p) == {"resolucion": 0.05, "origen": [-12.3, -4.5], "imagen": "map.pgm"}


def test_pgm_con_comentario_en_la_cabecera():
    raw = b"P5\n# made by hand\n2 2\n255\n" + bytes([0, 100, 205, 254])
    assert mapas.leer_pgm(raw) == (2, 2, bytes([0, 100, 205, 254]))


def test_pgm_a_png_cabecera_y_tamano():
    png = mapas.pgm_a_png(pgm(7, 5, fill=100))
    assert png.startswith(b"\x89PNG\r\n\x1a\n")
    length, kind = struct.unpack(">I4s", png[8:16])
    assert kind == b"IHDR"
    w, h, depth, colour = struct.unpack(">IIBB", png[16:26])
    assert (w, h, depth, colour) == (7, 5, 8, 4)          # grey + alpha: the tablet draws the plan over its glass


def _pixels(png):
    idat = png.index(b"IDAT")
    size = struct.unpack(">I", png[idat - 4:idat])[0]
    return zlib.decompress(png[idat + 4:idat + 4 + size])


def test_pgm_a_png_suelo_tenue_desconocido_transparente_muro_opaco():
    """map_server's trinary reading of make_map's PGM (occupied_thresh 0.65, free_thresh 0.196): 0..89 wall, 206..255 free, the rest (205) unknown.
    Drawn like a plan: walls solid, the floor a faint tint that shows the building's shape, the unknown left out."""
    raw = b"P5\n4 1\n255\n" + bytes([0, 89, 205, 254])
    assert _pixels(mapas.pgm_a_png(raw)) == b"\x00" + bytes([0, 170, 0, 170, 0, 0, 0, 40])


def test_cerrar_une_los_puntos_de_una_pared_y_deja_las_puertas():
    """A wall scanned as dots a pixel apart (2.5 cm) is drawn as a stroke; a 27 cm gap (a doorway) stays open."""
    w, h = 32, 9
    fila = bytearray([254] * w)
    for i in [*range(0, 12, 2), *range(22, 30, 2)]:
        fila[i] = 0
    datos = bytes([254] * w * 4) + bytes(fila) + bytes([254] * w * 4)
    out = mapas.cerrar(w, h, datos, 0.025)
    medio = out[4 * w:5 * w]
    assert all(medio[i] < 90 for i in [*range(0, 11), *range(22, 29)])
    assert all(medio[i] >= 90 for i in [*range(11, 22), *range(29, w)])
    assert out[:4 * w] == datos[:4 * w] and out[5 * w:] == datos[5 * w:]


def test_plano_dibuja_las_paredes_macizas(tmp_path):
    """A 11.5 m wall scanned as dots 10 cm apart (5 cm pixels): the plan the tablet gets has it solid."""
    w, h = 230, 9
    fila = bytes(0 if i % 2 == 0 else 254 for i in range(w))
    (tmp_path / "map.yaml").write_text(YAML)
    (tmp_path / "map.pgm").write_bytes(b"P5\n%d %d\n255\n" % (w, h) + bytes([254] * w * 4) + fila + bytes([254] * w * 4))
    px = _pixels(mapas.plano(tmp_path)[0])
    medio = px[4 * (1 + 2 * w) + 1:5 * (1 + 2 * w)]                 # each row: a filter byte, then grey and alpha per pixel
    assert medio[2 * 1 + 1] == medio[2 * 101 + 1] == medio[2 * 0 + 1] > 0     # the gaps between the dots drawn as the dots: wall


def test_limpiar_quita_lo_suelto_y_encuadra_el_edificio():
    """A 10 x 5 m plan at 5 cm: a 5 x 3 m room (16 m of wall) and, far to its right, a stray 15 x 15 cm speck (a reflection)."""
    w, h = 200, 100
    px = bytearray([254]) * (w * h)
    for c in range(20, 121):
        px[20 * w + c] = px[80 * w + c] = 0
    for r in range(20, 81):
        px[r * w + 20] = px[r * w + 120] = 0
    for r in range(45, 48):
        for c in range(180, 183):
            px[r * w + c] = 0
    limpio, caja = mapas.limpiar(w, h, bytes(px), 0.05)
    assert limpio[46 * w + 181] == 254 and limpio[20 * w + 50] == 0      # the speck goes, the room stays
    assert caja == [10, 10, 121, 81]                                       # the room's walls and 0.5 m around them, not the speck


def test_limpiar_un_plano_sin_paredes():
    assert mapas.limpiar(3, 2, bytes([205]) * 6, 0.05) == (bytes([205]) * 6, None)


def test_listar_da_el_encuadre(tmp_path):
    make_map(tmp_path, "Sala")
    assert mapas.listar(tmp_path)[0]["encuadre"] is None                  # all unknown: nothing to frame, the page shows the whole plan


def test_pgm_a_png_rechaza_lo_que_no_es_p5():
    with pytest.raises(ValueError):
        mapas.pgm_a_png(b"P2\n1 1\n255\n0\n")


def test_borrar_renombra(tmp_path):
    make_map(tmp_path, "Planta 1")
    nueva = mapas.borrar(tmp_path, "Planta 1")
    assert not (tmp_path / "Planta 1").exists()
    assert nueva.parent == tmp_path and nueva.name.startswith(".borrado-Planta 1-")
    assert (nueva / "map.pgm").exists()
    assert mapas.listar(tmp_path) == []


def test_borrar_no_sale_de_la_raiz(tmp_path):
    make_map(tmp_path, "Planta 1")
    with pytest.raises(ValueError):
        mapas.borrar(tmp_path, "../Planta 1")
    with pytest.raises(ValueError):
        mapas.borrar(tmp_path, "no existe")
