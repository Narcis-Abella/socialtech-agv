"""Checks of repeticion and of `--simulado --demo`: a made-up map folder, two rooms of 4 x 4 m with a door, as ops/make_map.sh leaves it."""
import asyncio
import math

import mapas
import pytest
import repeticion
import rutas
import simulado

RES, W, H = 0.05, 170, 90           # 8.5 x 4.5 m, origin (-0.25, -0.25): rooms x 0..4 and 4..8, a wall at x = 4 with a door at y 3..4


class Reloj:
    t = 0.0

    def __call__(self):
        return self.t



def rutas_de(rep):
    return rutas.Rutas(rep.meta, rep.w, rep.h, rep.plano, [p[1:3] for p in rep.poses])

def celda(x, y):
    return (H - 1 - int((y + 0.25) / RES)) * W + int((x + 0.25) / RES)


@pytest.fixture
def demo(tmp_path):
    d = tmp_path / "Sala"
    (d / "vs" / "run").mkdir(parents=True)
    img = bytearray([205]) * (W * H)
    for c in range(5, 166):
        for r in range(5, 86):
            x, y = c * RES - 0.25, (H - 1 - r) * RES - 0.25
            muro = c < 8 or c > 162 or r < 8 or r > 82 or (84 <= c <= 87 and y < 3)
            img[r * W + c] = 0 if muro else 254
    (d / "map.pgm").write_bytes(b"P5\n%d %d\n255\n" % (W, H) + bytes(img))
    # the SLAM's world is turned 90 degrees from the map: p_map = T p_world
    (d / "map.yaml").write_text(f"image: map.pgm\nresolution: {RES}\norigin: [-0.25, -0.25, 0.0]\n# T_map_world (row-major)\n# [0.0, -1.0, 0.0, 1.0]\n# [1.0, 0.0, 0.0, 1.0]\n# [0.0, 0.0, 1.0, 0.0]\n# [0.0, 0.0, 0.0, 1.0]\n")
    # 10 s from (1, 1) to (1, 3) in the map, looking along +y: +x in the SLAM's world
    (d / "vs" / "run" / "alidarState.txt").write_text("".join(f"{100 + i / 10} {i / 50} 0 0 0 0 0 1 0 0\n" for i in range(101)))
    (d / "places.yaml").write_text('- {name: "Fondo", x: 7.0, y: 1.0, yaw: 0.0}\n')
    return d


def test_trayectoria_en_el_mapa(demo):
    rep = repeticion.Repeticion(demo)
    t, x, y, yaw = rep.poses[-1]
    assert (round(t, 6), round(x, 6), round(y, 6)) == (10.0, 1.0, 3.0) and yaw == pytest.approx(math.pi / 2)


def test_barrido_no_ve_a_traves_del_muro(demo):
    rep = repeticion.Repeticion(demo)
    v = rep.barrido(0)                                                             # at (1, 1), in the first room
    assert v["tipo"] == "vista" and (v["pose"]["x"], v["pose"]["y"]) == (pytest.approx(1.0), pytest.approx(1.0))
    assert v["pared"] and v["suelo"] and all(c % 5 == 0 for p in v["pared"] + v["suelo"] for c in p)
    assert any(395 <= x <= 410 and y < 250 for x, y in v["pared"])                # the wall between the rooms (x 3.95-4.15 m)
    assert not any(x > 415 and y < 250 for x, y in v["pared"] + v["suelo"])        # and nothing behind it (only through the door, higher up)
    assert all(rep.plano[celda(x / 100 + 0.025, y / 100 + 0.025)] == 254 for x, y in v["suelo"])
    assert all(rep.plano[celda(x / 100 + 0.025, y / 100 + 0.025)] == 0 for x, y in v["pared"])
    assert rep.barrido(60)["pose"]["y"] == pytest.approx(3.0)                      # after the end of the recording: where it ended


def test_ruta_pasa_por_la_puerta(demo):
    rep = repeticion.Repeticion(demo)
    ruta = [(1.0, 1.0)] + rutas_de(rep).ruta((1.0, 1.0), (7.0, 1.0))
    assert ruta[-1] == (7.0, 1.0)
    for a, b in zip(ruta, ruta[1:]):
        for i in range(101):
            x, y = a[0] + (b[0] - a[0]) * i / 100, a[1] + (b[1] - a[1]) * i / 100
            assert rep.plano[celda(x, y)] == 254, (x, y)


def test_por_donde_paso_el_robot_hay_paso(demo):
    img = bytearray((demo / "map.pgm").read_bytes())                              # the plan shows the door walled up, the trajectory goes through it
    base = len(img) - W * H
    for r in range(H):
        for c in range(84, 88):
            img[base + r * W + c] = 0
    (demo / "map.pgm").write_bytes(bytes(img))
    with pytest.raises(ValueError):
        rutas_de(repeticion.Repeticion(demo)).ruta((1.0, 1.0), (7.0, 1.0))
    (demo / "vs" / "run" / "alidarState.txt").write_text("".join(f"{i / 10} 2.5 {-i / 20} 0 0 0 0 1 0 0\n" for i in range(101)))      # (1, 3.5) to (6, 3.5) in the map
    assert rutas_de(repeticion.Repeticion(demo)).ruta((1.0, 1.0), (7.0, 1.0))[-1] == (7.0, 1.0)


def test_grabar_con_demo(demo, tmp_path):
    async def run():
        raiz = tmp_path / "maps"
        nombre, rep, r = simulado.copiar_demo(raiz, demo), repeticion.Repeticion(demo), Reloj()
        assert [p["nombre"] for p in mapas.listar(raiz)[0]["lugares"]] == ["Fondo"]
        e = simulado.EnlaceFalso(r, rep.poses[0][1:], rutas_de(rep).ruta)
        m = simulado.ModosFalsos(raiz, reloj=r, enlace=e, demo=nombre, rep=rep)
        await m.grabar("Nuevo")
        assert "plano" not in m.estado["grabacion"]
        r.t = 5 + 11 / repeticion.ACELERADO
        await m.terminar_grabacion(True)
        r.t += 7
        assert m.estado["mapa"] == "Nuevo" and e.pose["y"] == pytest.approx(3.0)        # the chair stays where the recording ended
        assert [x["lugares"] for x in mapas.listar(raiz) if x["nombre"] == "Nuevo"] == [[]]
    asyncio.run(run())


def test_vista_simulada(demo, tmp_path):
    """--simulado --demo: while recording, the replayed run gives the live view's messages, as vista_mapeo does with FAST-LIO2."""
    async def run():
        raiz = tmp_path / "maps"
        nombre, rep, r = simulado.copiar_demo(raiz, demo), repeticion.Repeticion(demo), Reloj()
        e = simulado.EnlaceFalso(r, rep.poses[0][1:], rutas_de(rep).ruta)
        m = simulado.ModosFalsos(raiz, reloj=r, enlace=e, demo=nombre, rep=rep)
        assert m.vista(r()) is None                                                    # not recording
        await m.grabar("Nuevo")
        r.t += 1.0
        assert m.vista(r()) is None                                                    # still levelling
        r.t += 1.0
        vs = []
        for _ in range(10):
            r.t += 0.1
            vs.append(m.vista(r()))
        assert all(v and v["tipo"] == "vista" and v["pared"] for v in vs)
        e.enviar({"orden": "sim", "que": "sin_vista"})
        assert m.vista(r()) is None                                                    # the view cut off, the recording goes on
        assert m.estado["modo"] == "grabar"
        await m.terminar_grabacion(False)
        await m.grabar("Otro")
        r.t += 3.0
        assert m.vista(r()) is not None                                                # a new recording has its view again
    asyncio.run(run())
