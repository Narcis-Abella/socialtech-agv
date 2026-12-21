"""Checks of vista.Acumulado (what the tablet server keeps of the live view while recording, for tablets that connect late): no ROS."""
import math

import vista


class Reloj:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def msg(pared=(), suelo=(), pose=None):
    return {"tipo": "vista", "t": 0.0, "pose": pose, "pared": [list(c) for c in pared], "suelo": [list(c) for c in suelo]}


def test_acumulado_no_repite():
    a = vista.Acumulado(Reloj())
    for _ in range(100):
        a.anadir(msg(pared=[(100, 5)], suelo=[(0, 0)]))
    t = a.todo()
    assert t["tipo"] == "vista_todo" and t["pared"] == [[100, 5]] and t["suelo"] == [[0, 0]]


def test_senal():
    r = Reloj()
    a = vista.Acumulado(r)
    for i in range(10):
        r.t = i * 0.1
        out = a.anadir(msg())
    assert out["senal"] == 10 and out["tipo"] == "vista"
    r.t += 2.0
    assert a.anadir(msg())["senal"] == 1


def test_camino_cada_20_cm():
    a = vista.Acumulado(Reloj())
    for i in range(13):
        a.anadir(msg(pose={"x": i * 0.05, "y": 0.0, "yaw": 0.0}))
    assert [p[0] for p in a.todo()["camino"]] == [0.0, 0.2, 0.4, 0.6]


def test_vaciar():
    a = vista.Acumulado(Reloj())
    a.anadir(msg(pared=[(5, 5)], pose={"x": 1.0, "y": 1.0, "yaw": 0.0}))
    a.vaciar()
    assert a.todo() == {"tipo": "vista_todo", "pared": [], "suelo": [], "camino": [], "giro": 0.0}


def rectangulo(ancho, alto, grados):
    """The wall cells of an ancho x alto m room turned `grados` about its corner, as the live view sends them (5 cm cells, [x_cm, y_cm])."""
    a = math.radians(grados)
    celdas = set()
    for i in range(int(2 * (ancho + alto) / 0.02)):
        d = i * 0.02
        x, y = (d, 0) if d < ancho else (ancho, d - ancho) if d < ancho + alto else (2 * ancho + alto - d, alto) if d < 2 * ancho + alto else (0, 2 * (ancho + alto) - d)
        u, v = x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)
        celdas.add((math.floor(u * 20) * 5, math.floor(v * 20) * 5))
    return sorted(celdas)


def girar(celdas, grados):
    a = math.radians(grados)
    return [(x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)) for x, y in celdas]


def test_giro_pone_las_paredes_rectas():
    g = vista.giro(rectangulo(10, 6, 20))
    assert abs(g + 20) < 0.5, g


def test_giro_deja_el_plano_apaisado():
    """make_map.sh turns a map taller than wide (LANDSCAPE_RATIO) a quarter more: the live view turns the same, so it looks like the map it becomes."""
    g = vista.giro(rectangulo(6, 10, 0))
    assert abs(abs(g) - 90) < 0.5, g
    xs, ys = zip(*girar(rectangulo(6, 10, 0), g))
    assert max(xs) - min(xs) > max(ys) - min(ys)


def test_giro_con_pocas_paredes_no_gira():
    assert vista.giro(rectangulo(10, 6, 20)[:50]) == 0.0


def test_giro_va_en_los_mensajes_y_no_tiembla():
    a = vista.Acumulado(Reloj())
    a.poner_giro(-20.3)
    assert a.anadir(msg())["giro"] == -20.3 and a.todo()["giro"] == -20.3
    a.poner_giro(-20.8)                       # less than a degree: the tablet would redraw everything for nothing
    assert a.todo()["giro"] == -20.3
    a.poner_giro(69.7)
    assert a.todo()["giro"] == 69.7
    a.vaciar()
    assert a.todo()["giro"] == 0.0


def test_giro_no_da_bandazos():
    """While recording the room grows: a plan about as tall as wide keeps the quarter turn it has, or the view would flip 90 degrees back and forth."""
    casi_cuadrado = rectangulo(10, 10.5, 0)
    assert abs(vista.giro(casi_cuadrado)) < 0.5
    assert abs(vista.giro(casi_cuadrado, actual=90.0) - 90) < 0.5
    assert abs(vista.giro(rectangulo(10, 6, 0), actual=90.0)) < 0.5      # clearly wider than tall again: back to no turn


def test_muestra_usa_todas_las_paredes():
    """A random 1,500 of 20,000 wall cells gave turns 15 degrees apart on the same cells (board, 21/12): every wall cell counts, up to GIRO_PTS."""
    a = vista.Acumulado(Reloj())
    a.anadir(msg(pared=[(x, y) for x in range(0, 1000, 5) for y in range(0, 500, 5)]))
    assert len(a.muestra()) == 20000 and a.muestra() == a.muestra()


def test_giro_casi_igual_no_mueve_la_vista():
    """A turn barely straighter than the one in use (within GIRO_MARGEN) is not worth redrawing the view for."""
    assert vista.giro(rectangulo(10, 6, 0.5), actual=0.0) == 0.0
    assert abs(vista.giro(rectangulo(10, 6, 20), actual=0.0) + 20) < 0.5         # clearly straighter: it turns
