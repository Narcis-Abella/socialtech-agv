"""Checks of tablet_core.Tablet (the tablet server's decisions): no ROS, no board, no network. The bridge and the modes are small fakes; maps are real folders."""
import asyncio
import math
import time

import lugares
import pytest
import rutas
import tablet_core
import test_rutas

KEYS = {"tipo", "modo", "mapa", "ros", "ubicacion", "motivo", "pose", "viaje", "bateria", "parada", "grabacion", "procesado", "error", "silla", "simulado"}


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
    assert t.estado()["viaje"] == {"lugar": "Laboratorio", "estado": "pausado", "metros_restantes": None, "segundos_restantes": None, "ruta": [],
                                   "tipo": "transporte", "origen": None}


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
    assert t.estado()["viaje"] == {"lugar": "Laboratorio", "estado": "en_camino", "metros_restantes": None, "segundos_restantes": None, "ruta": [],
                                   "tipo": "transporte", "origen": None}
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


# ------------------------------------------------------------------ the chair's shared state (calling it from another device)
def silla(t):
    return t.estado()["silla"]


def llegar(enlace, estado="llegado"):
    enlace.state = {**enlace.state, "viaje": {"estado": estado, "metros_restantes": 0.0, "segundos_restantes": 0.0, "ruta": []}}


def test_silla_libre_al_empezar(tmp_path):
    t, *_ = setup(tmp_path)
    assert silla(t) == {"estado": "libre", "motivo": "", "de": None, "a": None, "aparato": None, "queda_s": None}


def test_silla_no_disponible_con_motivo(tmp_path):
    t, enlace, modos, _ = setup(tmp_path)
    enlace.state = {**enlace.state, "parada": True}
    assert silla(t)["estado"] == "no_disponible" and silla(t)["motivo"] == "La silla está parada"
    enlace.state = {**enlace.state, "parada": False, "ubicacion": "ubicandose", "pose": None}
    assert silla(t)["motivo"] == "La silla no sabe dónde está"
    enlace.conectado = False
    assert silla(t)["motivo"] == "No hay conexión con la silla"
    modos.estado = {**modos.estado, "modo": "grabar", "mapa": None}      # the bridge is off while recording: that is the reason, not the link
    assert silla(t)["motivo"] == "La silla no está en modo navegar"


def test_ir_a_es_transporte_y_ocupa(tmp_path):
    t, enlace, _, _ = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    assert silla(t)["estado"] == "transportando"            # before the bridge's first report too
    en_camino(enlace)
    s = silla(t)
    assert s["estado"] == "transportando" and s["a"] == "Laboratorio" and t.estado()["viaje"]["tipo"] == "transporte"
    llegar(enlace)
    assert silla(t)["estado"] == "ocupada" and silla(t)["a"] == "Laboratorio"
    assert orden(t, "dejar_libre")["ok"] and silla(t)["estado"] == "libre"


def test_transporte_cancelado_sigue_ocupada(tmp_path):
    """Whoever asked for the trip from the chair's tablet is still sitting on it."""
    t, enlace, _, _ = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    en_camino(enlace)
    orden(t, "cancelar")
    enlace.state = {**enlace.state, "viaje": None}
    assert silla(t)["estado"] == "ocupada"


def test_de_es_el_lugar_mas_cercano(tmp_path):
    t, enlace, _, _ = setup(tmp_path)
    orden(t, "ir_a", lugar="Cafetería")
    assert silla(t)["de"] is None                          # (1, 2) is more than 3 m from every place
    orden(t, "cancelar")
    enlace.state = {**enlace.state, "pose": {"x": 4.0, "y": 1.5, "yaw": 0.0}}
    orden(t, "ir_a", lugar="Cafetería")
    assert silla(t)["de"] == "Laboratorio" and t.estado()["viaje"]["origen"] == "Laboratorio"


def test_queda_usa_nav2_o_la_velocidad(tmp_path):
    t, enlace, _, _ = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    enlace.state = {**enlace.state, "viaje": {"estado": "en_camino", "metros_restantes": 8.0, "segundos_restantes": 25.0, "ruta": []}}
    assert silla(t)["queda_s"] == 25.0
    enlace.state = {**enlace.state, "viaje": {"estado": "en_camino", "metros_restantes": 8.0, "segundos_restantes": 0.0, "ruta": []}}
    assert silla(t)["queda_s"] == 20.0                  # 8 m at the default 0.4 m/s


def test_llamada_da_lo_que_falta(tmp_path):
    """Whoever called sees "llega en unos N min": the time left of a call under way too."""
    t, enlace, _, _ = setup(tmp_path)
    t._empezar_viaje("un punto del plano", 3.0, 4.0, 1.5, "llamada", "A")
    en_camino(enlace)
    assert silla(t)["estado"] == "buscando" and silla(t)["queda_s"] == 10.0


def test_velocidad_medida(tmp_path):
    t, enlace, _, reloj = setup(tmp_path)
    assert t.velocidad() == 0.4
    orden(t, "ir_a", lugar="Laboratorio")
    en_camino(enlace)
    for i in range(1, 121):                                 # 12 s at 0.25 m/s, a tick every 0.1 s
        reloj.t = i * 0.1
        enlace.state = {**enlace.state, "pose": {"x": 1.0 + 0.025 * i, "y": 2.0, "yaw": 0.0}}
        orden(t, "latido")
        run(t.tick())
    assert abs(t.velocidad() - 0.25) < 0.01


def test_ocupada_sobrevive_al_reinicio(tmp_path):
    t, enlace, modos, reloj = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    assert tablet_core.Tablet(modos, Enlace(), tmp_path, "1234", reloj=reloj).estado()["silla"]["estado"] == "ocupada"
    en_camino(enlace)
    run(t.tick())
    llegar(enlace)
    assert orden(t, "dejar_libre")["ok"]
    assert tablet_core.Tablet(modos, Enlace(), tmp_path, "1234", reloj=reloj).estado()["silla"]["estado"] == "libre"


def test_dejar_libre_en_viaje_se_rechaza(tmp_path):
    t, enlace, _, _ = setup(tmp_path)
    orden(t, "ir_a", lugar="Laboratorio")
    en_camino(enlace)
    assert orden(t, "dejar_libre")["error"] == "Termina o cancela el viaje primero"


def test_seguir_reenvia_el_destino(tmp_path):
    t, enlace, _, _ = setup(tmp_path)
    t._empezar_viaje("un punto del plano", 3.0, 4.0, 1.5, "llamada", "A")
    en_camino(enlace)
    orden(t, "pausar")
    enlace.state = {**enlace.state, "viaje": None}
    orden(t, "seguir")
    assert enlace.sent[-1] == {"orden": "ir_a", "x": 3.0, "y": 4.0, "yaw": 1.5}
    assert silla(t)["estado"] == "buscando" and silla(t)["aparato"] == "A" and t.estado()["viaje"]["tipo"] == "llamada"


def test_llegada_vieja_no_cuenta_para_un_viaje_nuevo(tmp_path):
    """The bridge reports the last trip's arrival for some tenths after a new goal: a call just made must not count as arrived."""
    t, enlace, _, _ = setup(tmp_path)
    llegar(enlace)
    t._empezar_viaje("un punto del plano", 3.0, 4.0, 1.5, "llamada", "A")
    run(t.tick())
    assert silla(t)["estado"] == "buscando"


def test_llamada_que_llega_ocupa_y_la_que_falla_libera(tmp_path):
    t, enlace, _, _ = setup(tmp_path)
    t._empezar_viaje("un punto del plano", 3.0, 4.0, 1.5, "llamada", "A")
    en_camino(enlace)
    run(t.tick())
    llegar(enlace)
    assert silla(t)["estado"] == "ocupada" and silla(t)["aparato"] == "A"
    orden(t, "dejar_libre")
    t._empezar_viaje("un punto del plano", 3.0, 4.0, 1.5, "llamada", "B")
    en_camino(enlace)
    run(t.tick())
    llegar(enlace, "fallido")
    assert silla(t)["estado"] == "libre"


def test_llamada_termina_al_cambiar_de_modo(tmp_path):
    t, enlace, modos, _ = setup(tmp_path)
    t._empezar_viaje("un punto del plano", 3.0, 4.0, 1.5, "llamada", "A")
    en_camino(enlace)
    run(t.tick())
    modos.estado = {**modos.estado, "modo": "grabar", "mapa": None}
    run(t.tick())
    modos.estado = {**modos.estado, "modo": "navegar", "mapa": "Planta_0"}
    enlace.state = {**enlace.state, "viaje": None}
    assert silla(t)["estado"] == "libre" and silla(t)["aparato"] is None


# ------------------------------------------------------------------ calling the chair to a point (estimar, llamar, cancelar_llamada)
def setup_sala(tmp_path):
    """A 10 x 6 m room with a wall across it (gap at the top); the chair at (1, 2); a saved place "Ventana" at (8, 1)."""
    meta, w, h, px = test_rutas.plano(muros=test_rutas.PARED_A_MEDIAS)
    d = tmp_path / "Sala"
    d.mkdir()
    (d / "map.yaml").write_text("image: map.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n")
    (d / "map.pgm").write_bytes(f"P5\n{w} {h}\n255\n".encode() + px)
    lugares.guardar(d, "Ventana", 8.0, 1.0, 0.0)
    reloj, enlace, modos = Reloj(), Enlace(), Modos("Sala")
    return tablet_core.Tablet(modos, enlace, tmp_path, "1234", reloj=reloj), enlace, modos, reloj, rutas.Rutas(meta, w, h, px)


def ir_a_enviados(enlace):
    return [m for m in enlace.sent if m["orden"] == "ir_a"]


def test_guardar_lugar_tocando_el_plano(tmp_path):
    """The second way to put a place: tapped on the plan, where the chair fits, with no yaw; the chair need not be there, nor know where it is."""
    t, enlace, _, _, _ = setup_sala(tmp_path)
    enlace.state = {**enlace.state, "ubicacion": "ubicandose", "pose": None}
    assert orden(t, "guardar_lugar", nombre="Puerta", x=5.0, y=2.0)["ok"]          # on the wall: moved beside it
    p = lugares.leer(tmp_path / "Sala")[-1]
    assert p["nombre"] == "Puerta" and p["yaw"] is None and abs(p["x"] - 5.0) > 0.3 and abs(p["y"] - 2.0) <= 0.5
    assert orden(t, "guardar_lugar", nombre="Fuera", x=50.0, y=2.0)["error"] == "Ahí no puede llegar"
    assert orden(t, "guardar_lugar", nombre="Nada", x="a", y=2.0)["error"] == "Ese punto no es válido"


def test_ir_a_un_lugar_sin_orientacion_llega_mirando_hacia_donde_va(tmp_path):
    t, enlace, _, _, r = setup_sala(tmp_path)
    orden(t, "guardar_lugar", nombre="Rincón", x=2.0, y=5.0)
    assert orden(t, "ir_a", lugar="Rincón")["ok"]
    (x0, y0), (x1, y1) = ([(1.0, 2.0)] + r.ruta((1.0, 2.0), (2.0, 5.0)))[-2:]
    assert ir_a_enviados(enlace)[-1] == {"orden": "ir_a", "x": 2.0, "y": 5.0, "yaw": pytest.approx(math.atan2(y1 - y0, x1 - x0))}


def test_sim_llevar(tmp_path):
    t, enlace, _, _, _ = setup_sala(tmp_path)
    assert orden(t, "sim", que="llevar", x=2.0, y=5.0)["error"] == "Orden no disponible"     # only the simulator: a real chair goes with its remote
    t.simulado = True
    assert t.estado()["simulado"] is True
    assert orden(t, "sim", que="llevar", x=5.0, y=2.0)["ok"]                         # on the wall: beside it
    m = enlace.sent[-1]
    assert m["orden"] == "sim" and m["que"] == "llevar" and abs(m["x"] - 5.0) > 0.3
    orden(t, "ir_a", lugar="Ventana")
    en_camino(enlace)
    assert orden(t, "sim", que="llevar", x=2.0, y=5.0)["error"] == "Termina o cancela el viaje primero"


def test_estimar_libre(tmp_path):
    t, _, _, _, r = setup_sala(tmp_path)
    resp = orden(t, "estimar", x=8.0, y=2.0)
    assert resp["ok"] and resp["motivo"] is None
    assert resp["segundos"] == pytest.approx(r.metros((1.0, 2.0), (8.0, 2.0)) / 0.4)


def test_estimar_transportando_suma_los_dos_tramos(tmp_path):
    t, enlace, _, _, r = setup_sala(tmp_path)
    orden(t, "ir_a", lugar="Ventana")
    en_camino(enlace)                                       # 10 s left, says Nav2
    assert orden(t, "estimar", x=2.0, y=5.0)["segundos"] == pytest.approx(10.0 + r.metros((8.0, 1.0), (2.0, 5.0)) / 0.4)


def test_ocupada_no_se_puede_llamar_y_da_motivo(tmp_path):
    t, enlace, _, _, _ = setup_sala(tmp_path)
    orden(t, "ir_a", lugar="Ventana")
    en_camino(enlace)
    run(t.tick())
    llegar(enlace)
    assert orden(t, "estimar", x=2.0, y=5.0) == {"tipo": "respuesta", "id": 7, "ok": True, "error": None, "segundos": None, "motivo": "La silla está ocupada"}
    assert orden(t, "llamar", x=2.0, y=5.0, aparato="A")["error"] == "La silla está ocupada"


def test_llamar_manda_ir_a_y_queda_buscando(tmp_path):
    t, enlace, _, _, r = setup_sala(tmp_path)
    assert orden(t, "llamar", x=5.0, y=1.0, aparato="A")["ok"]          # on the wall: the chair goes to the nearest place it fits
    (ir,) = ir_a_enviados(enlace)
    assert (ir["x"], ir["y"]) == r.punto_libre((5.0, 1.0)) != (5.0, 1.0)
    s = silla(t)
    assert s["estado"] == "buscando" and s["aparato"] == "A" and s["a"] == "un punto del plano"
    assert t.estado()["viaje"]["tipo"] == "llamada"


def test_llamar_a_una_pared(tmp_path):
    t, enlace, _, _, _ = setup_sala(tmp_path)
    assert orden(t, "llamar", x=5.0, y=-3.0, aparato="A")["error"] == "Ahí no puede llegar"     # off the plan
    assert orden(t, "estimar", x=5.0, y=-3.0)["error"] == "Ahí no puede llegar"
    assert orden(t, "estimar", x="cerca", y=1.0)["error"] == "Ese punto no es válido"
    assert ir_a_enviados(enlace) == [] and silla(t)["estado"] == "libre"


def test_dos_llamadas_a_la_vez(tmp_path):
    t, enlace, _, _, _ = setup_sala(tmp_path)

    async def dos():
        return await asyncio.gather(t.manejar({"orden": "llamar", "x": 8.0, "y": 2.0, "aparato": "A", "id": 1}),
                                    t.manejar({"orden": "llamar", "x": 2.0, "y": 5.0, "aparato": "B", "id": 2}))
    a, b = run(dos())
    assert [a["ok"], b["ok"]].count(True) == 1
    assert (b if a["ok"] else a)["error"] == "Ya la ha llamado otra persona"
    assert len(ir_a_enviados(enlace)) == 1


def test_llamada_que_llega_ocupa_y_ya_no_la_necesito(tmp_path):
    t, enlace, _, _, _ = setup_sala(tmp_path)
    orden(t, "llamar", x=8.0, y=2.0, aparato="A")
    assert t.estado()["viaje"]["lugar"] == "cerca de Ventana"
    en_camino(enlace)
    run(t.tick())
    llegar(enlace)
    assert silla(t)["estado"] == "ocupada" and silla(t)["aparato"] == "A"
    assert orden(t, "cancelar_llamada", aparato="B")["error"] == "Esta llamada no es tuya"
    assert orden(t, "cancelar_llamada", aparato="A")["ok"] and silla(t)["estado"] == "libre"


def test_cancelar_llamada_ajena_se_rechaza(tmp_path):
    t, enlace, _, _, _ = setup_sala(tmp_path)
    assert orden(t, "cancelar_llamada", aparato="A")["error"] == "No hay ninguna llamada"
    orden(t, "llamar", x=8.0, y=2.0, aparato="A")
    en_camino(enlace)
    assert orden(t, "cancelar_llamada", aparato="B")["error"] == "Esta llamada no es tuya"
    assert {"orden": "cancelar"} not in enlace.sent
    assert orden(t, "cancelar_llamada", aparato="A")["ok"]
    assert enlace.sent[-1] == {"orden": "cancelar"}
    enlace.state = {**enlace.state, "viaje": None}
    assert silla(t)["estado"] == "libre"


def test_llamada_fallida_deja_libre(tmp_path):
    t, enlace, _, _, _ = setup_sala(tmp_path)
    assert orden(t, "llamar", x=8.0, y=2.0, aparato="A")["ok"]
    en_camino(enlace)
    run(t.tick())
    llegar(enlace, "fallido")
    assert silla(t)["estado"] == "libre"


def test_latido_para_tambien_una_llamada(tmp_path):
    t, enlace, _, reloj, _ = setup_sala(tmp_path)
    orden(t, "llamar", x=8.0, y=2.0, aparato="A")
    en_camino(enlace)
    reloj.t = 1.6
    run(t.tick())
    assert {"orden": "parar"} in enlace.sent


def test_estimar_no_bloquea(tmp_path, monkeypatch):
    """The routes of a big map take a while the first time: the heartbeat watchdog (tick every 0.1 s) must not wait for them."""
    t, *_ = setup_sala(tmp_path)
    de_carpeta = rutas.Rutas.de_carpeta

    def lento(carpeta):
        time.sleep(0.3)
        return de_carpeta(carpeta)
    monkeypatch.setattr(rutas.Rutas, "de_carpeta", staticmethod(lento))
    ticks = []

    async def contar():
        while True:
            ticks.append(1)
            await asyncio.sleep(0.01)

    async def todo():
        c = asyncio.ensure_future(contar())
        r = await t.manejar({"orden": "estimar", "x": 8.0, "y": 2.0, "id": 1})
        c.cancel()
        return r
    assert run(todo())["ok"]
    assert len(ticks) >= 10


def test_sin_poder_guardar_la_silla_el_vigilante_sigue(tmp_path):
    """<maps>/.silla cannot be written (disk full, permissions): the state stays in memory, and tick() (the heartbeat watchdog) and the order go on."""
    t, enlace, _, _ = setup(tmp_path)
    (tmp_path / ".silla").mkdir()                           # writing it fails
    assert orden(t, "ir_a", lugar="Laboratorio")["ok"]
    assert silla(t)["estado"] == "transportando"
    orden(t, "cancelar")
    t._empezar_viaje("un punto del plano", 3.0, 4.0, 1.5, "llamada", "A")
    en_camino(enlace)
    run(t.tick())
    llegar(enlace)
    run(t.tick())
    assert silla(t)["estado"] == "ocupada"
