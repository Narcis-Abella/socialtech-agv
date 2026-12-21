"""Checks of simulado (the fake robot behind tablet_host.py --simulado): no ROS, no board."""
import asyncio

import mapas
import simulado


class Reloj:
    def __init__(self, t=0.0):
        self.t = t

    def __call__(self):
        return self.t


def lugar(raiz, nombre):
    m = mapas.listar(raiz)[0]
    return next(p for p in m["lugares"] if p["nombre"] == nombre)


def test_mapa_demo_se_lista_con_siete_lugares(tmp_path):
    nombre = simulado.crear_mapa_demo(tmp_path)
    assert nombre == "Planta_0_IQS"
    m = mapas.listar(tmp_path)[0]
    assert (m["nombre"], m["ancho"], m["alto"], m["resolucion"], m["origen"]) == ("Planta_0_IQS", 1000, 600, 0.05, [0.0, 0.0])
    assert [p["nombre"] for p in m["lugares"]] == ["Recepción", "Aula 3", "Laboratorio", "Ascensor", "Cafetería", "Baños", "Biblioteca"]
    assert lugar(tmp_path, "Recepción") == {"nombre": "Recepción", "x": 7.5, "y": 22.5, "yaw": 0.0}


def test_arranca_ubicandose_y_luego_ok():
    r = Reloj()
    e = simulado.EnlaceFalso(r)
    assert e.ultimo()["ubicacion"] == "ubicandose"
    r.t = 3.6
    assert e.ultimo()["ubicacion"] == "ok" and e.ultimo()["pose"] == {"x": 7.5, "y": 22.5, "yaw": 0.0}


def test_ir_a_llega(tmp_path):
    simulado.crear_mapa_demo(tmp_path)
    r = Reloj()
    e = simulado.EnlaceFalso(r)
    r.t = 4.0                      # localized: the start-up takes 3.5 s
    lab = lugar(tmp_path, "Laboratorio")
    e.enviar({"orden": "ir_a", "x": lab["x"], "y": lab["y"], "yaw": lab["yaw"]})
    s = e.ultimo()
    assert s["viaje"]["estado"] == "en_camino" and s["viaje"]["metros_restantes"] > 10
    assert s["viaje"]["ruta"][-1] == [lab["x"], lab["y"]]
    r.t = 6.0
    assert 0 < e.ultimo()["viaje"]["metros_restantes"] < s["viaje"]["metros_restantes"]
    r.t = 40.0
    s = e.ultimo()
    assert s["viaje"]["estado"] == "llegado"
    assert abs(s["pose"]["x"] - lab["x"]) < 1e-6 and abs(s["pose"]["y"] - lab["y"]) < 1e-6


def test_parar_congela_la_pose(tmp_path):
    simulado.crear_mapa_demo(tmp_path)
    r = Reloj()
    e = simulado.EnlaceFalso(r)
    r.t = 4.0                      # localized: the start-up takes 3.5 s
    lab = lugar(tmp_path, "Laboratorio")
    e.enviar({"orden": "ir_a", "x": lab["x"], "y": lab["y"], "yaw": 0.0})
    r.t = 5.0
    e.enviar({"orden": "parar"})
    pose = e.ultimo()["pose"]
    r.t = 20.0
    s = e.ultimo()
    assert s["parada"] is True and s["viaje"] is None and s["pose"] == pose
    e.enviar({"orden": "soltar_parada"})
    assert e.ultimo()["parada"] is False


def test_sim_obstaculo_espera(tmp_path):
    simulado.crear_mapa_demo(tmp_path)
    r = Reloj()
    e = simulado.EnlaceFalso(r)
    r.t = 4.0                      # localized: the start-up takes 3.5 s
    lab = lugar(tmp_path, "Laboratorio")
    e.enviar({"orden": "ir_a", "x": lab["x"], "y": lab["y"], "yaw": 0.0})
    e.enviar({"orden": "sim", "que": "obstaculo"})
    pose = e.ultimo()["pose"]
    r.t = 6.0
    assert e.ultimo()["viaje"]["estado"] == "esperando" and e.ultimo()["pose"] == pose
    r.t = 8.0
    assert e.ultimo()["viaje"]["estado"] == "en_camino"


def test_sim_fallo_termina_el_viaje(tmp_path):
    """Nav2 aborting a goal (blocked for good): the trip ends as fallido and stays so."""
    simulado.crear_mapa_demo(tmp_path)
    r = Reloj()
    e = simulado.EnlaceFalso(r)
    r.t = 4.0
    lab = lugar(tmp_path, "Laboratorio")
    e.enviar({"orden": "ir_a", "x": lab["x"], "y": lab["y"], "yaw": 0.0})
    r.t = 5.0
    pose = e.ultimo()["pose"]
    e.enviar({"orden": "sim", "que": "fallo"})
    r.t = 9.0
    assert e.ultimo()["viaje"]["estado"] == "fallido" and e.ultimo()["pose"] == pose


def test_sim_perdida_vuelve_a_ok(tmp_path):
    simulado.crear_mapa_demo(tmp_path)
    r = Reloj()
    e = simulado.EnlaceFalso(r)
    r.t = 4.0                      # localized: the start-up takes 3.5 s
    lab = lugar(tmp_path, "Laboratorio")
    e.enviar({"orden": "ir_a", "x": lab["x"], "y": lab["y"], "yaw": 0.0})
    e.enviar({"orden": "sim", "que": "perdida"})
    s = e.ultimo()
    assert s["ubicacion"] == "perdida" and s["viaje"] is None          # the supervisor cancels the goal
    r.t = 5.5
    assert e.ultimo()["ubicacion"] == "ubicandose"
    r.t = 8.5
    assert e.ultimo()["ubicacion"] == "ok"


def test_sim_llevar_pone_la_silla_donde_se_toca():
    """The fake chair has no remote: «Llevar la silla aquí» on the places screen sets it there, facing the way it went."""
    reloj = Reloj(4.0)
    e = simulado.EnlaceFalso(reloj, inicio=(1.0, 1.0, 0.0))
    reloj.t = 8.0                                          # located
    e.enviar({"orden": "sim", "que": "llevar", "x": 1.0, "y": 3.0})
    assert e.ultimo()["pose"] == {"x": 1.0, "y": 3.0, "yaw": 1.5707963267948966}
    assert e.ultimo()["viaje"] is None


def test_sim_bateria():
    e = simulado.EnlaceFalso(Reloj(4.0))
    e.enviar({"orden": "sim", "que": "bateria"})
    assert e.ultimo()["bateria"] == {"voltios": 22.9, "porcentaje": None}


def test_grabar_y_procesar_crea_mapa_nuevo(tmp_path):
    async def run():
        simulado.crear_mapa_demo(tmp_path)
        r = Reloj()
        m = simulado.ModosFalsos(tmp_path, reloj=r)
        await m.navegar("Planta_0_IQS")
        assert m.estado["modo"] == "navegar" and m.estado["mapa"] == "Planta_0_IQS"
        await m.grabar("Aula")
        assert m.estado["grabacion"] == {"nombre": "Aula", "segundos": 0, "fase": "quieta"}
        r.t = 6.0
        assert m.estado["grabacion"]["fase"] == "moviendo"
        await m.terminar_grabacion(True)
        assert m.estado["modo"] == "procesar" and m.estado["procesado"]["mapa"] == "Aula"
        r.t = 13.0
        assert m.estado["modo"] == "navegar" and m.estado["mapa"] == "Aula"
        assert [x["nombre"] for x in mapas.listar(tmp_path)] == ["Aula", "Planta_0_IQS"]
        assert mapas.listar(tmp_path)[0]["lugares"] == []
    asyncio.run(run())


def test_descartar_no_crea_nada(tmp_path):
    async def run():
        simulado.crear_mapa_demo(tmp_path)
        m = simulado.ModosFalsos(tmp_path, reloj=Reloj())
        await m.grabar("Aula")
        await m.terminar_grabacion(False)
        assert m.estado["modo"] == "reposo"
        assert [x["nombre"] for x in mapas.listar(tmp_path)] == ["Planta_0_IQS"]
    asyncio.run(run())
