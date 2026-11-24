"""Checks of tablet_host (HTTP + WebSocket) in --simulado mode, on a free local port. Needs the `websockets` package (pip install websockets==15.0.1)."""
import asyncio
import json
import urllib.request

import pytest

websockets = pytest.importorskip("websockets")
from websockets.asyncio.client import connect  # noqa: E402

import simulado  # noqa: E402
import tablet_host  # noqa: E402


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
        await tablet_host.arranque(modos, tmp_path)
        assert modos.estado["modo"] == "navegar" and modos.estado["mapa"] == "Planta_0_IQS"
        modos2 = simulado.ModosFalsos(tmp_path / "vacio", reloj=lambda: 0.0)
        (tmp_path / "vacio").mkdir()
        (tmp_path / "vacio" / ".ultimo").write_text("Borrado\n")
        await tablet_host.arranque(modos2, tmp_path / "vacio")
        assert modos2.estado["modo"] == "reposo"
    asyncio.run(run())
