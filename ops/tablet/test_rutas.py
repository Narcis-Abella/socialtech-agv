"""Checks of rutas.Rutas (routes on a map's plan, for the fake chair's trips and for the time the chair would take to reach whoever calls it)."""
import math

import rutas

RES = 0.05


def plano(w_m=10.0, h_m=6.0, muros=()):
    """(meta, w, h, pixels) of a w_m x h_m room at 5 cm: free (254) inside a one-pixel wall, plus the boxes in `muros` (x0, y0, x1, y1 in metres) as wall."""
    w, h = round(w_m / RES), round(h_m / RES)
    px = bytearray([254]) * (w * h)
    for r in range(h):
        for c in range(w):
            x, y = (c + 0.5) * RES, (h - 1 - r + 0.5) * RES
            if r in (0, h - 1) or c in (0, w - 1) or any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in muros):
                px[r * w + c] = 0
    return {"resolucion": RES, "origen": [0.0, 0.0]}, w, h, bytes(px)


PARED_A_MEDIAS = [(4.95, 0.0, 5.05, 4.5)]     # a wall across the room with a gap at the top


def test_rodea_la_pared():
    r = rutas.Rutas(*plano(muros=PARED_A_MEDIAS))
    assert r.metros((2.0, 1.0), (8.0, 1.0)) > 9          # 6 m in a straight line; around the wall's end it is longer
    assert r.ruta((2.0, 1.0), (8.0, 1.0))[-1] == (8.0, 1.0)


def test_cabe_por_una_puerta_algo_mas_ancha_que_ella():
    """The Tracer is 0.58 m wide (Nav2's footprint): a 0.70 m door lets it through; a 0.50 m one does not."""
    def con_puerta(ancho):
        return rutas.Rutas(*plano(muros=[(4.95, 0.0, 5.05, 3.0 - ancho / 2), (4.95, 3.0 + ancho / 2, 5.05, 6.0)]))
    assert con_puerta(0.70).metros((2.0, 3.0), (8.0, 3.0)) is not None
    assert con_puerta(0.50).metros((2.0, 3.0), (8.0, 3.0)) is None


def test_punto_en_la_pared_se_acerca():
    r = rutas.Rutas(*plano(muros=PARED_A_MEDIAS))
    p = r.punto_libre((5.0, 1.0))
    assert p is not None and math.dist(p, (5.0, 1.0)) <= 0.5
    assert r.metros((2.0, 1.0), p) is not None


def test_punto_libre_se_queda_donde_esta():
    r = rutas.Rutas(*plano())
    assert r.punto_libre((3.0, 3.0)) == (3.0, 3.0)


def test_punto_lejos_de_todo_hueco():
    r = rutas.Rutas(*plano(muros=[(6.0, 0.0, 10.0, 6.0)]))
    assert r.punto_libre((8.0, 3.0)) is None              # 2 m inside a wall block
    assert r.punto_libre((5.0, -3.0)) is None             # off the plan


def test_sin_camino():
    r = rutas.Rutas(*plano(muros=[(4.95, 0.0, 5.05, 6.0)]))
    assert r.metros((2.0, 1.0), (8.0, 1.0)) is None


def test_de_carpeta(tmp_path):
    meta, w, h, px = plano(muros=PARED_A_MEDIAS)
    (tmp_path / "map.yaml").write_text("image: map.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n")
    (tmp_path / "map.pgm").write_bytes(f"P5\n{w} {h}\n255\n".encode() + px)
    assert rutas.Rutas.de_carpeta(tmp_path).metros((2.0, 1.0), (8.0, 1.0)) == rutas.Rutas(meta, w, h, px).metros((2.0, 1.0), (8.0, 1.0))
