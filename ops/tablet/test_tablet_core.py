"""Checks of tablet_core.Tablet (the tablet server's decisions): no ROS, no board, no network. The bridge and the modes are small fakes; maps are real folders."""
import asyncio

import lugares
import tablet_core

KEYS = {"tipo", "modo", "mapa", "ros", "ubicacion", "motivo", "pose", "viaje", "bateria", "parada", "grabacion", "procesado", "error"}


class Reloj:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class Enlace:
    def __init__(self):
        self.sent = []
        self.state = {"ubicacion": "ok", "motivo": "confirmed", "pose": {"x": 1.0, "y": 2.0, "yaw": 0.5}, "viaje": None,
                      "bateria": {"voltios": 25.4, "porcentaje": None}, "parada": False}
        self.conectado = True

    def enviar(self, msg):
        self.sent.append(msg)

    def ultimo(self):
        return self.state


class Modos:
    def __init__(self, mapa="Planta_0"):
        self.calls = []
        self.estado = {"modo": "navegar", "mapa": mapa, "grabacion": None, "procesado": None, "error": None}

    async def navegar(self, mapa):
        self.calls.append(("navegar", mapa))
        self.estado = {**self.estado, "modo": "navegar", "mapa": mapa}

    async def grabar(self, nombre):
        self.calls.append(("grabar", nombre))
        self.estado = {**self.estado, "modo": "grabar", "mapa": None}

    async def terminar_grabacion(self, guardar):
        self.calls.append(("terminar", guardar))

    async def parar_todo(self):
        self.calls.append(("parar_todo",))


def make_map(root, name):
    d = root / name
    d.mkdir(parents=True)
    (d / "map.yaml").write_text("image: map.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n")
    (d / "map.pgm").write_bytes(b"P5\n2 2\n255\n" + bytes(4))
    return d


def setup(tmp_path, simulado=False):
    d = make_map(tmp_path, "Planta_0")
    make_map(tmp_path, "Planta_1")
    lugares.guardar(d, "Laboratorio", 5.0, 1.0, 0.0)
    lugares.guardar(d, "Cafetería", -2.0, 3.0, 1.0)
    reloj, enlace, modos = Reloj(), Enlace(), Modos()
    t = tablet_core.Tablet(modos, enlace, tmp_path, "1234", reloj=reloj, simulado=simulado)
    return t, enlace, modos, reloj


def run(coro):
    return asyncio.run(coro)


def orden(t, _orden, **args):
    return run(t.manejar({"orden": _orden, "id": 7, **args}))


def en_camino(enlace):
    enlace.state = {**enlace.state, "viaje": {"estado": "en_camino", "metros_restantes": 5.0, "segundos_restantes": 10.0, "ruta": [[1, 2], [5, 1]]}}


def test_respuesta_lleva_el_id(tmp_path):
    t, *_ = setup(tmp_path)
    assert orden(t, "latido") == {"tipo": "respuesta", "id": 7, "ok": True, "error": None}


def test_dos_conexiones_ultima_orden_manda(tmp_path):
    t, enlace, _, _ = setup(tmp_path)
    assert orden(t, "ir_a", lugar="Laboratorio")["ok"]
    assert orden(t, "ir_a", lugar="Cafetería")["ok"]
    assert enlace.sent[-1] == {"orden": "ir_a", "x": -2.0, "y": 3.0, "yaw": 1.0}
    en_camino(enlace)
    assert t.estado()["viaje"]["lugar"] == "Cafetería"


def test_latido_de_cualquiera_mantiene_el_viaje(tmp_path):
    t, enlace, _, reloj = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    en_camino(enlace)
    for ts in (1.0, 2.0, 3.0):
        reloj.t = ts
        orden(t, "latido")
        run(t.tick())
    assert {"orden": "parar"} not in enlace.sent


def test_sin_latido_1_5_s_para(tmp_path):
    t, enlace, _, reloj = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    en_camino(enlace)
    reloj.t = 1.4
    run(t.tick())
    assert {"orden": "parar"} not in enlace.sent
    reloj.t = 1.6
    run(t.tick())
    assert enlace.sent.count({"orden": "parar"}) == 1
    assert t.estado()["error"] == "Se perdió la conexión con la tablet: silla parada"
    reloj.t = 2.0
    run(t.tick())
    assert enlace.sent.count({"orden": "parar"}) == 1      # once, not every tick


def test_sin_viaje_no_hace_falta_latido(tmp_path):
    t, enlace, _, reloj = setup(tmp_path)
    reloj.t = 100.0
    run(t.tick())
    assert enlace.sent == []


def test_mapear_con_viaje_se_rechaza(tmp_path):
    t, enlace, modos, _ = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    en_camino(enlace)
    r = orden(t, "empezar_mapeado", nombre="Aula", pin="1234")
    assert r == {"tipo": "respuesta", "id": 7, "ok": False, "error": "Termina o cancela el viaje antes de mapear"}
    assert modos.calls == []


def test_empezar_mapeado_usa_un_nombre_de_carpeta_seguro(tmp_path):
    t, _, modos, _ = setup(tmp_path)
    assert orden(t, "empezar_mapeado", nombre="  Planta 2 · Biblioteca ", pin="1234")["ok"]
    assert modos.calls == [("grabar", "Planta_2_Biblioteca")]


def test_empezar_mapeado_rechaza_nombre_repetido_o_vacio(tmp_path):
    t, _, modos, _ = setup(tmp_path)
    assert orden(t, "empezar_mapeado", nombre="Planta 0", pin="1234")["error"] == "Ya hay un mapa llamado «Planta_0»"
    assert orden(t, "empezar_mapeado", nombre="···", pin="1234")["error"] == "Pon un nombre al recinto"
    assert modos.calls == []


def test_guardar_lugar_sin_ubicar_se_rechaza(tmp_path):
    t, enlace, _, _ = setup(tmp_path)
    enlace.state = {**enlace.state, "ubicacion": "ubicandose"}
    r = orden(t, "guardar_lugar", nombre="Entrada")
    assert r["error"] == "La silla no sabe dónde está: espera a que se ubique"
    assert [p["nombre"] for p in lugares.leer(tmp_path / "Planta_0")] == ["Laboratorio", "Cafetería"]


def test_guardar_lugar_usa_la_pose_del_bridge(tmp_path):
    t, _, _, _ = setup(tmp_path)
    v = t.version_mapas
    assert orden(t, "guardar_lugar", nombre="Entrada")["ok"]
    assert lugares.leer(tmp_path / "Planta_0")[-1] == {"nombre": "Entrada", "x": 1.0, "y": 2.0, "yaw": 0.5}
    assert t.version_mapas == v + 1
    assert orden(t, "guardar_lugar", nombre="entrada")["error"] == "Ya hay un lugar llamado «entrada»"


def test_borrar_lugar(tmp_path):
    t, *_ = setup(tmp_path)
    assert orden(t, "borrar_lugar", nombre="Cafetería")["ok"]
    assert [p["nombre"] for p in lugares.leer(tmp_path / "Planta_0")] == ["Laboratorio"]


def test_ir_a_lugar_de_otro_mapa(tmp_path):
    t, *_ = setup(tmp_path)
    assert orden(t, "ir_a", lugar="Biblioteca")["error"] == "Ese lugar no está en el mapa activo"


def test_ir_a_con_parada(tmp_path):
    t, enlace, _, _ = setup(tmp_path)
    enlace.state = {**enlace.state, "parada": True}
    assert orden(t, "ir_a", lugar="Laboratorio")["error"] == "La silla está parada: pulsa Seguir primero"


def test_pausar_y_seguir_reenvian_el_mismo_lugar(tmp_path):
    t, enlace, _, _ = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    en_camino(enlace)
    assert orden(t, "pausar")["ok"]
    assert enlace.sent[-1] == {"orden": "cancelar"}
    enlace.state = {**enlace.state, "viaje": None}
    assert t.estado()["viaje"]["estado"] == "pausado" and t.estado()["viaje"]["lugar"] == "Laboratorio"
    assert orden(t, "seguir")["ok"]
    assert enlace.sent[-1] == {"orden": "ir_a", "x": 5.0, "y": 1.0, "yaw": 0.0}


def test_parar_soltar_y_seguir(tmp_path):
    t, enlace, _, _ = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    en_camino(enlace)
    orden(t, "parar")
    assert enlace.sent[-1] == {"orden": "parar"}
    enlace.state = {**enlace.state, "viaje": None, "parada": True}
    assert t.estado()["parada"] is True and t.estado()["viaje"]["estado"] == "pausado"
    orden(t, "soltar_parada")
    assert enlace.sent[-1] == {"orden": "soltar_parada"}
    enlace.state = {**enlace.state, "parada": False}
    assert orden(t, "seguir")["ok"] and enlace.sent[-1]["orden"] == "ir_a"


def test_cancelar_olvida_el_lugar(tmp_path):
    t, enlace, _, _ = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    orden(t, "cancelar")
    enlace.state = {**enlace.state, "viaje": None}
    assert t.estado()["viaje"] is None
    assert orden(t, "seguir")["error"] == "No hay ningún viaje que seguir"


def test_pin_incorrecto(tmp_path):
    t, _, modos, _ = setup(tmp_path)
    assert orden(t, "empezar_mapeado", nombre="Aula", pin="0000")["error"] == "PIN incorrecto"
    assert orden(t, "borrar_mapa", mapa="Planta_1", pin="0000")["error"] == "PIN incorrecto"
    assert modos.calls == [] and (tmp_path / "Planta_1").exists()


def test_no_borra_mapa_activo(tmp_path):
    t, *_ = setup(tmp_path)
    assert orden(t, "borrar_mapa", mapa="Planta_0", pin="1234")["error"] == "No se puede borrar el mapa que está en uso"
    assert orden(t, "borrar_mapa", mapa="Planta_1", pin="1234")["ok"]
    assert [m["nombre"] for m in t.mapas_msg()["mapas"]] == ["Planta_0"]


def test_usar_mapa_escribe_ultimo(tmp_path):
    t, _, modos, _ = setup(tmp_path)
    assert orden(t, "usar_mapa", mapa="Planta_1")["ok"]
    assert modos.calls == [("navegar", "Planta_1")]
    assert (tmp_path / ".ultimo").read_text().strip() == "Planta_1"
    assert orden(t, "usar_mapa", mapa="../etc")["ok"] is False


def test_terminar_y_descartar_mapeado(tmp_path):
    t, _, modos, _ = setup(tmp_path)
    modos.estado = {**modos.estado, "modo": "grabar"}
    assert orden(t, "terminar_mapeado")["ok"]
    assert orden(t, "descartar_mapeado")["ok"]
    assert modos.calls == [("terminar", True), ("terminar", False)]


def test_mapa_nuevo_navegando_se_anota_como_ultimo(tmp_path):
    t, _, modos, _ = setup(tmp_path)
    make_map(tmp_path, "Aula")
    v = t.version_mapas
    modos.estado = {**modos.estado, "modo": "navegar", "mapa": "Aula"}
    run(t.tick())
    assert (tmp_path / ".ultimo").read_text().strip() == "Aula"
    assert t.version_mapas == v + 1


def test_sim_rechazado_fuera_de_simulado(tmp_path):
    t, enlace, _, _ = setup(tmp_path)
    assert orden(t, "sim", que="perdida")["error"] == "Orden no disponible"
    t2, enlace2, _, _ = setup(tmp_path / "otro", simulado=True)
    assert orden(t2, "sim", que="ninguno")["ok"] and enlace2.sent == []
    assert orden(t2, "sim", que="perdida")["ok"] and enlace2.sent == [{"orden": "sim", "que": "perdida"}]


def test_orden_desconocida_y_argumento_que_falta(tmp_path):
    t, *_ = setup(tmp_path)
    assert orden(t, "volar")["error"] == "Orden desconocida: volar"
    assert orden(t, "ir_a")["error"] == "Falta «lugar»"


def test_estado_tiene_todas_las_claves(tmp_path):
    t, enlace, modos, _ = setup(tmp_path)
    assert set(t.estado()) == KEYS
    assert t.estado()["tipo"] == "estado" and t.estado()["ros"] is True
    modos.estado = {**modos.estado, "modo": "reposo", "mapa": None}
    s = t.estado()
    assert set(s) == KEYS and s["ubicacion"] == "desconocida" and s["pose"] is None


def test_mapas_msg(tmp_path):
    t, *_ = setup(tmp_path)
    m = t.mapas_msg()
    assert m["tipo"] == "mapas" and [x["nombre"] for x in m["mapas"]] == ["Planta_0", "Planta_1"]
    assert [p["nombre"] for p in m["mapas"][0]["lugares"]] == ["Laboratorio", "Cafetería"]


def test_viaje_cortado_por_el_supervisor_queda_pausado(tmp_path):
    """The supervisor cancels the goal when the chair gets lost: the trip is kept as paused, so the tablet can offer to go on once it is localized."""
    t, enlace, _, reloj = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    en_camino(enlace)
    run(t.tick())
    enlace.state = {**enlace.state, "viaje": None, "ubicacion": "perdida"}
    run(t.tick())
    assert t.estado()["viaje"] == {"lugar": "Laboratorio", "estado": "pausado", "metros_restantes": None, "segundos_restantes": None, "ruta": []}


def test_comprobar_pin(tmp_path):
    t, *_ = setup(tmp_path)
    assert orden(t, "comprobar_pin", pin="1234")["ok"]
    assert orden(t, "comprobar_pin", pin="9999")["error"] == "PIN incorrecto"


def test_viaje_cortado_se_ve_pausado_sin_esperar_al_tick(tmp_path):
    """The state broadcast right after an order (before the next tick) must already show the cut trip as paused, not as no trip."""
    t, enlace, _, _ = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    en_camino(enlace)
    t.estado()
    enlace.state = {**enlace.state, "viaje": None, "ubicacion": "perdida"}
    assert t.estado()["viaje"]["estado"] == "pausado"


def test_viaje_llegado_no_revive_como_pausado(tmp_path):
    t, enlace, _, _ = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    en_camino(enlace)
    run(t.tick())
    enlace.state = {**enlace.state, "viaje": {"estado": "llegado", "metros_restantes": 0.0, "segundos_restantes": 0.0, "ruta": []}}
    assert t.estado()["viaje"]["estado"] == "llegado"
    enlace.state = {**enlace.state, "viaje": None}
    run(t.tick())
    assert t.estado()["viaje"] is None


def test_viaje_aceptado_se_ve_antes_de_que_lo_anuncie_el_bridge(tmp_path):
    """The real bridge reports a new trip some tenths after the order: no "no trip" in between, or the tablet leaves the trip screen. Not for ever either."""
    t, enlace, _, reloj = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    reloj.t = 0.3
    assert t.estado()["viaje"] == {"lugar": "Laboratorio", "estado": "en_camino", "metros_restantes": None, "segundos_restantes": None, "ruta": []}
    en_camino(enlace)
    orden(t, "pausar")
    enlace.state = {**enlace.state, "viaje": None}
    orden(t, "seguir")
    assert t.estado()["viaje"]["estado"] == "en_camino"
    reloj.t = 2.0
    assert t.estado()["viaje"] is None


def test_salir_de_navegar_olvida_el_viaje(tmp_path):
    """A trip belongs to one navigation run on one map: recording a new map, or switching maps, ends it."""
    t, enlace, modos, _ = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    en_camino(enlace)
    run(t.tick())
    modos.estado = {**modos.estado, "modo": "grabar", "mapa": None}
    run(t.tick())
    modos.estado = {**modos.estado, "modo": "navegar", "mapa": "Planta_1"}
    enlace.state = {**enlace.state, "viaje": None}
    run(t.tick())
    assert t.estado()["viaje"] is None
    assert orden(t, "seguir")["error"] == "No hay ningún viaje que seguir"
