"""Checks of tablet_host (HTTP + WebSocket) in --simulado mode, on a free local port. Needs the `websockets` package (pip install websockets==15.0.1)."""
import asyncio
import json
import urllib.request

import pytest

websockets = pytest.importorskip("websockets")
from websockets.asyncio.client import connect  # noqa: E402

import simulado  # noqa: E402
import tablet_host  # noqa: E402
from test_repeticion import demo  # noqa: E402,F401  (fixture)


async def arrancar(tmp_path):
    app = tablet_host.App(simulado=True, mapas_dir=tmp_path, puerto=0)
    await app.iniciar()
    return app, app.puerto


def get(port, path):
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}{path}", timeout=3) as r:
            return r.status, r.headers.get("Content-Type"), r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.headers.get("Content-Type"), b""


def test_ws_recibe_mapas_y_estado_al_conectar(tmp_path):
    async def run():
        app, port = await arrancar(tmp_path)
        async with connect(f"ws://127.0.0.1:{port}/ws") as ws:
            first = [json.loads(await ws.recv()) for _ in range(2)]
            assert [m["tipo"] for m in first] == ["mapas", "estado"]
            assert first[0]["mapas"][0]["nombre"] == "Planta_0_IQS"
            assert first[1]["modo"] == "navegar" and first[1]["mapa"] == "Planta_0_IQS"
        await app.cerrar()
    asyncio.run(run())


def test_orden_con_id_tiene_respuesta(tmp_path):
    async def run():
        app, port = await arrancar(tmp_path)
        async with connect(f"ws://127.0.0.1:{port}/ws") as ws:
            await ws.send(json.dumps({"orden": "sim", "que": "ninguno", "id": 3}))
            for _ in range(20):
                m = json.loads(await ws.recv())
                if m["tipo"] == "respuesta":
                    break
            assert m == {"tipo": "respuesta", "id": 3, "ok": True, "error": None}
            await ws.send("not json")
            for _ in range(20):
                m = json.loads(await ws.recv())
                if m["tipo"] == "respuesta":
                    break
            assert m["ok"] is False
        await app.cerrar()
    asyncio.run(run())


def test_png_del_mapa_demo(tmp_path):
    async def run():
        app, port = await arrancar(tmp_path)
        status, ctype, body = await asyncio.to_thread(get, port, "/mapas/Planta_0_IQS.png")
        assert (status, ctype) == (200, "image/png") and body.startswith(b"\x89PNG")
        status, _, _ = await asyncio.to_thread(get, port, "/mapas/No%20existe.png")
        assert status == 404
        await app.cerrar()
    asyncio.run(run())


def test_ruta_fuera_de_web_da_404(tmp_path):
    async def run():
        app, port = await arrancar(tmp_path)
        for path in ("/../tablet_core.py", "/%2e%2e/tablet_core.py", "/web/../../tablet_core.py"):
            status, _, _ = await asyncio.to_thread(get, port, path)
            assert status == 404, path
        await app.cerrar()
    asyncio.run(run())


def test_arranca_navegando_con_el_ultimo_mapa(tmp_path):
    async def run():
        simulado.crear_mapa_demo(tmp_path)
        (tmp_path / ".ultimo").write_text("Planta_0_IQS\n")
        modos = simulado.ModosFalsos(tmp_path, reloj=lambda: 0.0)
        await tablet_host.arranque(modos, tmp_path, espera=0.05)
        assert modos.estado["modo"] == "navegar" and modos.estado["mapa"] == "Planta_0_IQS"
        modos2 = simulado.ModosFalsos(tmp_path / "vacio", reloj=lambda: 0.0)
        (tmp_path / "vacio").mkdir()
        (tmp_path / "vacio" / ".ultimo").write_text("Borrado\n")
        await tablet_host.arranque(modos2, tmp_path / "vacio", espera=0.05)
        assert modos2.estado["modo"] == "reposo"
    asyncio.run(run())


class ModosQueFallan:
    """nav_live.sh failing the first `fallos` times as it does at boot while the Livox is still powering up (FAIL: Livox ... does not answer)."""

    def __init__(self, fallos):
        self.fallos, self.intentos = fallos, 0
        self.estado = {"modo": "reposo", "mapa": None, "grabacion": None, "procesado": None, "error": None}

    async def navegar(self, mapa):
        self.intentos += 1
        if self.intentos <= self.fallos:
            self.estado = {**self.estado, "modo": "reposo", "mapa": None, "error": "FAIL: Livox 192.168.1.126 does not answer"}
        else:
            self.estado = {**self.estado, "modo": "navegar", "mapa": mapa, "error": None}


def test_arranque_reintenta_si_la_navegacion_falla(tmp_path):
    async def run():
        simulado.crear_mapa_demo(tmp_path)
        (tmp_path / ".ultimo").write_text("Planta_0_IQS\n")
        m = ModosQueFallan(2)
        await tablet_host.arranque(m, tmp_path, intentos=5, espera=0.05)
        assert m.intentos == 3 and m.estado["modo"] == "navegar"
        m2 = ModosQueFallan(99)
        await tablet_host.arranque(m2, tmp_path, intentos=3, espera=0.01)
        assert m2.intentos == 3 and m2.estado["modo"] == "reposo"        # gives up, the error stays for the tablet to show
    asyncio.run(run())


def test_grabando_png_ya_no_existe(tmp_path, demo):
    """The plan of a replayed recording is gone: what the tablet draws while recording is the live view (vista), in simulation too."""
    async def run():
        app = tablet_host.App(simulado=True, mapas_dir=tmp_path / "maps", puerto=0, demo=demo)
        await app.iniciar()
        port = app.puerto
        await app.modos.grabar("Aula")
        assert (await asyncio.to_thread(get, port, "/mapas/.grabando.png"))[0] == 404
        await app.cerrar()
    asyncio.run(run())


def vista(pared, x=0.0):
    return {"tipo": "vista", "t": 0.0, "pose": {"x": x, "y": 0.0, "yaw": 0.0}, "pared": pared, "suelo": []}


async def recibir(ws, tipo, n=40):
    for _ in range(n):
        m = json.loads(await asyncio.wait_for(ws.recv(), 3))
        if m["tipo"] == tipo:
            return m
    raise AssertionError(f"no {tipo} in {n} messages")


def test_vista_todo_al_conectar(tmp_path):
    async def run():
        app, port = await arrancar(tmp_path)
        await app.modos.grabar("Aula")
        await asyncio.sleep(0.25)       # the first scan comes seconds after the start (the still phase): the server has seen the recording begin
        app._vista(vista([[100, 0]]))
        app._vista(vista([[200, 5]], x=1.0))
        async with connect(f"ws://127.0.0.1:{port}/ws") as ws:
            t = await recibir(ws, "vista_todo")
            assert t["pared"] == [[100, 0], [200, 5]] and t["camino"] == [[0.0, 0.0], [1.0, 0.0]]
        await app.cerrar()
    asyncio.run(run())


def test_vista_se_reenvia(tmp_path):
    async def run():
        app, port = await arrancar(tmp_path)
        await app.modos.grabar("Aula")
        async with connect(f"ws://127.0.0.1:{port}/ws") as ws:
            await recibir(ws, "estado")
            app._vista(vista([[100, 0]]))
            v = await recibir(ws, "vista")
            assert v["pared"] == [[100, 0]] and v["senal"] == 1
        await app.cerrar()
    asyncio.run(run())


def test_vista_se_endereza(tmp_path):
    """The server works out the turn that puts the walls straight (vista.giro) in the background and sends it with the scans."""
    from test_vista import rectangulo

    async def run():
        app, port = await arrancar(tmp_path)
        await app.modos.grabar("Aula")
        await asyncio.sleep(0.25)
        app._vista(vista([list(c) for c in rectangulo(10, 6, 20)]))
        async with connect(f"ws://127.0.0.1:{port}/ws") as ws:
            for _ in range(30):
                await asyncio.sleep(0.1)
                if app.acumulado.giro:
                    break
            app._vista(vista([[100, 0]]))
            v = await recibir(ws, "vista")
            assert abs(v["giro"] + 20) < 0.5, v["giro"]
        await app.cerrar()
    asyncio.run(run())


def test_nueva_grabacion_vacia(tmp_path):
    async def run():
        app, port = await arrancar(tmp_path)
        await app.modos.grabar("Aula")
        await asyncio.sleep(0.25)
        app._vista(vista([[100, 0]]))
        await app.modos.terminar_grabacion(False)
        await asyncio.sleep(0.25)
        await app.modos.grabar("Aula2")
        await asyncio.sleep(0.25)
        async with connect(f"ws://127.0.0.1:{port}/ws") as ws:
            t = await recibir(ws, "vista_todo")
            assert t["pared"] == [] and t["camino"] == []
        await app.cerrar()
    asyncio.run(run())


def test_llamar_sirve_la_pagina(tmp_path):
    """The call page (/llamar, on another device) is the tablet's own page: tablet.js draws only the call view there."""
    async def run():
        app, port = await arrancar(tmp_path)
        for ruta in ("/llamar", "/llamar?x=1"):
            status, ctype, body = await asyncio.to_thread(get, port, ruta)
            assert status == 200 and ctype.startswith("text/html") and b"tablet.js" in body
        await app.cerrar()
    asyncio.run(run())


def test_llamar_de_punta_a_punta(tmp_path):
    async def run():
        app, port = await arrancar(tmp_path)
        async with connect(f"ws://127.0.0.1:{port}/ws") as ws:
            async def hasta(cond):
                while True:
                    m = json.loads(await ws.recv())
                    if cond(m):
                        return m
            await asyncio.wait_for(hasta(lambda m: m["tipo"] == "estado" and m["ubicacion"] == "ok"), 8)     # the fake chair localizes in 3.5 s
            await ws.send(json.dumps({"orden": "estimar", "x": 25.0, "y": 15.0, "id": 1}))
            r = await asyncio.wait_for(hasta(lambda m: m["tipo"] == "respuesta"), 5)
            assert r["ok"] and r["segundos"] > 0
            await ws.send(json.dumps({"orden": "llamar", "x": 25.0, "y": 15.0, "aparato": "prueba", "id": 2}))
            assert (await asyncio.wait_for(hasta(lambda m: m["tipo"] == "respuesta"), 5))["ok"]
            e = await asyncio.wait_for(hasta(lambda m: m["tipo"] == "estado"), 2)
            assert e["silla"]["estado"] == "buscando" and e["silla"]["aparato"] == "prueba"
        await app.cerrar()
    asyncio.run(run())
