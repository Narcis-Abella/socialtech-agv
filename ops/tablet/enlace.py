"""The tablet server's link to tablet_bridge (inside the robot container, host network): TCP on 127.0.0.1:8765, one JSON object per line each way.
The server sends orders and a heartbeat every latido_s; the bridge answers with its state about five times a second (see the README of ops/tablet).
While the bridge is not there (the container is starting, or the board is not navigating) there is no state and orders are dropped, not queued: a STOP
queued now and delivered when the next navigation starts would stop a chair nobody is watching. The bridge stops the chair on its own when this link goes
quiet during a trip, so a dropped STOP is covered.
While recording, vista_mapeo (the live view) speaks on the same port: its lines ({"tipo": "vista", ...}) go to al_vista and are not a state."""
import asyncio
import contextlib
import json


class EnlaceRos:
    def __init__(self, host="127.0.0.1", puerto=8765, latido_s=0.5, reintento_s=1.0, al_vista=None):
        self.host, self.puerto, self.latido_s, self.reintento_s, self.al_vista = host, puerto, latido_s, reintento_s, al_vista
        self.conectado = False
        self._ultimo = None
        self._writer = None
        self._tarea = None

    def ultimo(self):
        return self._ultimo if self.conectado else None

    def enviar(self, msg):
        if self._writer is not None and self.conectado:
            self._writer.write(json.dumps(msg).encode() + b"\n")

    def iniciar(self):
        self._tarea = asyncio.get_running_loop().create_task(self._bucle())

    async def cerrar(self):
        if self._tarea:
            self._tarea.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await self._tarea
        self._cortar()

    def _cortar(self):
        self.conectado, self._ultimo = False, None
        if self._writer is not None:
            self._writer.close()
            self._writer = None

    async def _latir(self):
        while True:
            self.enviar({"orden": "latido"})
            await asyncio.sleep(self.latido_s)

    async def _bucle(self):
        while True:
            try:
                reader, self._writer = await asyncio.open_connection(self.host, self.puerto)
            except OSError:
                await asyncio.sleep(self.reintento_s)
                continue
            self.conectado = True
            latido = asyncio.get_running_loop().create_task(self._latir())
            try:
                while line := await reader.readline():
                    try:
                        m = json.loads(line)
                    except ValueError:
                        continue
                    if isinstance(m, dict) and m.get("tipo") == "vista":
                        if self.al_vista:
                            self.al_vista(m)
                    else:
                        self._ultimo = m
            except OSError:
                pass
            finally:
                latido.cancel()
                self._cortar()
            await asyncio.sleep(self.reintento_s)
