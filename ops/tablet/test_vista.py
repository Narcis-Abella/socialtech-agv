"""Checks of vista.Acumulado (what the tablet server keeps of the live view while recording, for tablets that connect late): no ROS."""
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
    assert a.todo() == {"tipo": "vista_todo", "pared": [], "suelo": [], "camino": []}
