#!/usr/bin/env python3
"""The tablet server, on the board's host (outside docker: it starts and stops the containers). It serves the tablet's web page over the robot's own Wi-Fi,
one WebSocket per tablet for orders and state, and each map's plan as a PNG.
  python3 ops/tablet/tablet_host.py [--simulado] [--puerto 8080] [--mapas ~/maps]
--simulado: no board, no ROS, no docker (simulado.py): a demo floor in a temporary folder and a fake chair, for working on the tablet from a laptop.
On the board it runs as the systemd unit host/socialtech-tablet.service (host/setup_host.sh, TABLET=1 in robot.conf), with ~/venv-ops/bin/python3
(websockets==15.0.1). At start it navigates on the last map used (<maps>/.ultimo), if that map still exists.
Protocol and decisions: tablet_core.py; the link to tablet_bridge: enlace.py; the modes: modos.py; README.md next to this file."""
import argparse
import asyncio
import contextlib
import json
import os
import tempfile
import time
import urllib.parse
from pathlib import Path

from websockets.asyncio.server import serve
from websockets.datastructures import Headers
from websockets.exceptions import ConnectionClosed
from websockets.http11 import Response

import enlace
import mapas
import modos
import repeticion
import rutas
import simulado as simulado_mod   # `simulado` is also App's flag
import tablet_core
import vista

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
GIRO_S = 3.0      # s between two recalculations of the live view's turn (vista.giro: ~0.1 s for 22,000 wall cells on the board)
TIPOS = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8",
         ".svg": "image/svg+xml", ".png": "image/png", ".json": "application/json", ".ico": "image/x-icon"}


async def arranque(modos_, raiz, intentos=6, espera=15.0):
    """Navigate on the last map used when the board boots, if it is still there (the design's "starts by itself in navigation mode").
    At boot the Livox may still be powering up and nav_live.sh stops with "FAIL: Livox ... does not answer": try again, `espera` s apart, up to
    `intentos` times; a run still navigating after `espera` s counts as started. Stops trying as soon as someone at the tablet does something else."""
    f = Path(raiz) / ".ultimo"
    if not f.exists():
        return
    nombre = f.read_text().strip()
    if nombre not in [m["nombre"] for m in mapas.listar(raiz)]:
        return
    loop = asyncio.get_running_loop()
    for _ in range(intentos):
        await modos_.navegar(nombre)
        t_end = loop.time() + espera
        while loop.time() < t_end:
            e = modos_.estado
            if e["modo"] == "reposo" and e["error"]:
                break
            if e["modo"] not in ("navegar", "cambiando") or e["mapa"] not in (None, nombre):
                return                          # someone took over (mapping, another map)
            await asyncio.sleep(min(1.0, espera / 5))
        e = modos_.estado
        if not (e["modo"] == "reposo" and e["error"]):
            return
        await asyncio.sleep(espera)


def _respuesta(status, body=b"", tipo="text/plain; charset=utf-8"):
    reason = {200: "OK", 404: "Not Found", 400: "Bad Request"}.get(status, "OK")
    return Response(status, reason, Headers([("Content-Type", tipo), ("Content-Length", str(len(body))), ("Cache-Control", "no-cache")]), body)


class App:
    def __init__(self, simulado=False, mapas_dir=None, puerto=8080, web_dir=HERE / "web", pin=None, demo=None):
        self.simulado, self.puerto, self.web = simulado, puerto, Path(web_dir).resolve()
        self.pin = pin or os.environ.get("TABLET_PIN", "1234")
        if simulado:
            self.raiz = Path(mapas_dir) if mapas_dir else Path(tempfile.mkdtemp(prefix="tablet-sim-"))
            rep = repeticion.Repeticion(demo) if demo else None
            nombre = simulado_mod.copiar_demo(self.raiz, demo) if demo else simulado_mod.crear_mapa_demo(self.raiz)
            if not (self.raiz / ".ultimo").exists():
                (self.raiz / ".ultimo").write_text(nombre + "\n")
            self.enlace = simulado_mod.EnlaceFalso(time.monotonic, rep.poses[0][1:], rutas.Rutas(rep.meta, rep.w, rep.h, rep.plano, [p[1:3] for p in rep.poses]).ruta, acelerado=2) if rep else simulado_mod.EnlaceFalso(time.monotonic)
            self.modos = simulado_mod.ModosFalsos(self.raiz, reloj=time.monotonic, enlace=self.enlace, demo=nombre, rep=rep)
        else:
            self.raiz = Path(mapas_dir or Path.home() / "maps")
            self.enlace = enlace.EnlaceRos(al_vista=self._vista)
            self.modos = modos.Modos(REPO, self.raiz)
        self.tablet = tablet_core.Tablet(self.modos, self.enlace, self.raiz, self.pin, simulado=simulado)
        self.clientes = set()
        self.acumulado = vista.Acumulado()
        self._png = {}
        self._server = self._bucle_t = self._vista_t = None

    # ------------------------------------------------------------------ HTTP
    def _estatico(self, ruta):
        rel = urllib.parse.unquote(ruta.split("?", 1)[0]).lstrip("/") or "index.html"
        f = (self.web / rel).resolve()
        if self.web not in f.parents or not f.is_file():
            return _respuesta(404, b"not found")
        return _respuesta(200, f.read_bytes(), TIPOS.get(f.suffix, "application/octet-stream"))

    def _plano(self, ruta):
        nombre = urllib.parse.unquote(ruta.split("?", 1)[0])[len("/mapas/"):]
        if not nombre.endswith(".png"):
            return _respuesta(404, b"not found")
        try:
            d = mapas.carpeta(self.raiz, nombre[:-4])
        except ValueError:
            return _respuesta(404, b"not found")
        pgm = d / "map.pgm"
        clave = (str(pgm), pgm.stat().st_mtime)
        if clave not in self._png:
            self._png = {clave: mapas.pgm_a_png(pgm.read_bytes())}
        return _respuesta(200, self._png[clave], "image/png")

    def _http(self, connection, request):
        if request.path.split("?", 1)[0] == "/ws":
            return None
        if request.path.startswith("/mapas/"):
            return self._plano(request.path)
        if request.path.split("?", 1)[0] == "/llamar":
            return self._estatico("/index.html")          # the call page, for other devices: tablet.js draws only the call view there
        return self._estatico(request.path)

    # ------------------------------------------------------------------ WebSocket
    async def _mandar(self, ws, msg):
        with contextlib.suppress(ConnectionClosed):
            await ws.send(json.dumps(msg, ensure_ascii=False))

    async def _difundir(self, msg):
        await asyncio.gather(*(self._mandar(ws, msg) for ws in list(self.clientes)))

    def _vista(self, msg):
        """One scan of the live view (vista_mapeo while recording): to every tablet now, and kept for those that connect later."""
        asyncio.get_running_loop().create_task(self._difundir(self.acumulado.anadir(msg)))

    async def _cliente(self, ws):
        self.clientes.add(ws)
        try:
            await self._mandar(ws, self.tablet.mapas_msg())
            await self._mandar(ws, self.tablet.estado())
            if self.modos.estado["modo"] == "grabar":
                await self._mandar(ws, self.acumulado.todo())
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                    if not isinstance(msg, dict):
                        raise ValueError
                except ValueError:
                    await self._mandar(ws, {"tipo": "respuesta", "id": None, "ok": False, "error": "Mensaje no válido"})
                    continue
                r = await self.tablet.manejar(msg)
                if msg.get("id") is not None or not r["ok"]:
                    await self._mandar(ws, r)
                if msg.get("orden") != "latido":
                    await self._difundir(self.tablet.estado())
        except ConnectionClosed:
            pass
        finally:
            self.clientes.discard(ws)

    async def _bucle(self):
        version, ultimo, t_ultimo, grabacion = self.tablet.version_mapas, None, 0.0, None
        giro_t, giro_de, t_giro = None, None, 0.0
        while True:
            await self.tablet.tick()
            g = self.modos.estado["grabacion"] if self.modos.estado["modo"] == "grabar" else None
            if g and g["nombre"] != grabacion:          # a new recording: the live view starts empty
                self.acumulado.vaciar()
            grabacion = g and g["nombre"]
            if giro_t and giro_t.done():                # the turn that puts the walls straight, from a thread: never blocks the page
                if not giro_t.exception() and giro_de == grabacion:
                    self.acumulado.poner_giro(giro_t.result())
                giro_t = None
            if grabacion and not giro_t and time.monotonic() - t_giro >= GIRO_S:
                t_giro, giro_de = time.monotonic(), grabacion
                giro_t = asyncio.ensure_future(asyncio.to_thread(vista.giro, self.acumulado.muestra(), self.acumulado.giro))
            if self.tablet.version_mapas != version:
                version = self.tablet.version_mapas
                await self._difundir(self.tablet.mapas_msg())
            e = self.tablet.estado()
            now = time.monotonic()
            if e != ultimo or now - t_ultimo >= 0.5:
                ultimo, t_ultimo = e, now
                await self._difundir(e)
            await asyncio.sleep(0.1)

    async def _vista_simulada(self):
        """--simulado: the live view of the replayed recording at 10 Hz, as FAST-LIO2 gives it, on a fixed beat (the state loop's 0.1 s plus its work is slower)."""
        t = time.monotonic()
        while True:
            t += 0.1
            await asyncio.sleep(max(0.0, t - time.monotonic()))
            v = self.modos.vista(time.monotonic())
            if v:
                self._vista(v)

    # ------------------------------------------------------------------ life
    async def iniciar(self):
        if isinstance(self.enlace, enlace.EnlaceRos):
            self.enlace.iniciar()
        self._arranque_t = asyncio.get_running_loop().create_task(arranque(self.modos, self.raiz))   # retries for minutes at boot: never blocks the page
        self._server = await serve(self._cliente, "0.0.0.0", self.puerto, process_request=self._http)
        self.puerto = next(iter(self._server.sockets)).getsockname()[1]
        self._bucle_t = asyncio.get_running_loop().create_task(self._bucle())
        if self.simulado:
            self._vista_t = asyncio.get_running_loop().create_task(self._vista_simulada())

    async def cerrar(self):
        if getattr(self, "_arranque_t", None):
            self._arranque_t.cancel()
        for tarea in (self._bucle_t, self._vista_t):
            if tarea:
                tarea.cancel()
                with contextlib.suppress(asyncio.CancelledError):
                    await tarea
        if self._server:
            self._server.close()
            await self._server.wait_closed()
        if isinstance(self.enlace, enlace.EnlaceRos):
            await self.enlace.cerrar()



def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument("--simulado", action="store_true")
    ap.add_argument("--puerto", type=int, default=8080)
    ap.add_argument("--mapas", type=Path, default=None)
    ap.add_argument("--demo", type=Path, default=None, help="with --simulado: a map folder of ops/make_map.sh to use instead of the invented floor")
    a = ap.parse_args()
    if a.demo and not a.simulado:
        ap.error("--demo needs --simulado")

    async def run():
        app = App(simulado=a.simulado, mapas_dir=a.mapas, puerto=a.puerto, demo=a.demo)
        await app.iniciar()
        print(f"tablet: http://localhost:{app.puerto}  (maps in {app.raiz}{', SIMULATED chair' if a.simulado else ''})", flush=True)
        await asyncio.Future()

    with contextlib.suppress(KeyboardInterrupt):
        asyncio.run(run())


if __name__ == "__main__":
    main()
