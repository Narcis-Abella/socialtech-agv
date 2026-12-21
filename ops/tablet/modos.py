"""The board's four modes for the tablet, run with the ops/ scripts exactly as a person runs them over ssh: idle ("reposo"), recording a bag ("grabar",
ops/record_bag.sh), building a map from it ("procesar", ops/make_map.sh) and navigating on a map ("navegar", ops/nav_live.sh with PROD NAV BASE TABLET).

One heavy job at a time (nav_live.sh refuses to start next to a running container): before a mode starts, the running one is stopped with the Ctrl-C a person
would type, then SIGTERM if it is still there after espera_senal, and the board must show no container (docker ps -q empty) within espera_docker.
The scripts get a pseudo-terminal: record_bag.sh runs `docker run -t`, which refuses to start without one, and with a terminal "Ctrl-C" is the byte 0x03
written to it, the same keystroke the scripts were written for (nav_live.sh's recorder, record_bag.sh's trap). While one mode stops and the next starts,
the mode is "cambiando". A script that exits on its own with a code other than 0 or 130 leaves the board idle with its last "FAIL:" line as the error."""
import asyncio
import fcntl
import os
import re
import shutil
import signal
import termios
import threading
import time
from pathlib import Path

ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")


def orden_navegar(repo, mapa):
    return ["env", "PROD=1", "NAV=1", "BASE=1", "TABLET=1", f"{repo}/ops/nav_live.sh", mapa]


def orden_grabar(repo, nombre):
    return ["env", "VISTA=1", f"{repo}/ops/record_bag.sh", nombre]   # VISTA: the live view on the tablet while recording


def orden_procesar(repo, bolsa, mapa):
    return [f"{repo}/ops/make_map.sh", bolsa, mapa]


class ProcesoPty:
    """A script on a pseudo-terminal: lineas() yields its output lines, senal(SIGINT) types Ctrl-C, senal(other) signals its process group."""

    def __init__(self, proc, master):
        self.proc, self.master = proc, master
        self._q = asyncio.Queue()
        loop = asyncio.get_running_loop()
        threading.Thread(target=self._leer, args=(loop,), daemon=True).start()

    def _leer(self, loop):
        buf = b""
        while True:
            try:
                chunk = os.read(self.master, 4096)
            except OSError:            # EIO on Linux once the child side is closed
                chunk = b""
            if not chunk:
                break
            buf += chunk
            *lines, buf = buf.split(b"\n")
            for line in lines:
                loop.call_soon_threadsafe(self._q.put_nowait, line)
        if buf:
            loop.call_soon_threadsafe(self._q.put_nowait, buf)
        loop.call_soon_threadsafe(self._q.put_nowait, None)

    async def lineas(self):
        while True:
            line = await self._q.get()
            if line is None:
                return
            yield ANSI.sub("", line.decode("utf-8", "replace")).strip("\r ")

    def senal(self, sig):
        try:
            if sig == signal.SIGINT:
                os.write(self.master, b"\x03")
            else:
                os.killpg(self.proc.pid, sig)
        except OSError:
            pass                       # already gone

    async def esperar(self):
        rc = await self.proc.wait()
        try:
            os.close(self.master)
        except OSError:
            pass
        return rc


async def lanzar_en_pty(args):
    master, slave = os.openpty()
    try:
        # the pty becomes the new session's controlling terminal: without it Linux turns 0x03 into no signal at all (bash takes the terminal by itself, sh does not)
        proc = await asyncio.create_subprocess_exec(*args, stdin=slave, stdout=slave, stderr=slave, start_new_session=True,
                                                    preexec_fn=lambda: fcntl.ioctl(0, termios.TIOCSCTTY, 0))
    finally:
        os.close(slave)
    return ProcesoPty(proc, master)


async def docker_ps_vacio():
    try:
        p = await asyncio.create_subprocess_exec("docker", "ps", "-q", stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL)
        out, _ = await p.communicate()
        return p.returncode == 0 and not out.strip()
    except OSError:
        return False


class Modos:
    def __init__(self, repo, mapas, bolsas=None, lanzar=lanzar_en_pty, docker_libre=docker_ps_vacio, reloj=time.monotonic,
                 espera_senal=10.0, espera_docker=30.0):
        self.repo, self.mapas = Path(repo), Path(mapas)
        self.bolsas = Path(bolsas or os.environ.get("BAG_DIR") or Path.home() / "rosbags" / "records")   # where ops/record_bag.sh puts them
        self._lanzar, self._docker_libre, self._reloj = lanzar, docker_libre, reloj
        self.espera_senal, self.espera_docker = espera_senal, espera_docker
        self._modo, self._mapa, self._error = "reposo", None, None
        self._grab = None             # {"nombre", "t0", "fase"}
        self._proc_info = None        # {"mapa", "t0", "ultima_linea"}
        self._proc = self._tarea = None
        self._parando = False

    @property
    def estado(self):
        now = self._reloj()
        g = self._grab and {"nombre": self._grab["nombre"], "segundos": round(now - self._grab["t0"]), "fase": self._grab["fase"]}
        p = self._proc_info and {"mapa": self._proc_info["mapa"], "segundos": round(now - self._proc_info["t0"]), "ultima_linea": self._proc_info["ultima_linea"]}
        return {"modo": self._modo, "mapa": self._mapa, "grabacion": g if self._modo == "grabar" else None,
                "procesado": p if self._modo == "procesar" else None, "error": self._error}

    # ------------------------------------------------------------------ the modes
    async def navegar(self, mapa):
        await self._arrancar("navegar", orden_navegar(self.repo, mapa), mapa=mapa, al_salir=self._salio_sin_pedirlo)

    async def grabar(self, nombre):
        await self._arrancar("grabar", orden_grabar(self.repo, nombre), grab={"nombre": nombre, "fase": "quieta"}, al_salir=self._salio_sin_pedirlo)

    async def procesar(self, bolsa, mapa):
        async def listo(rc):
            asyncio.get_running_loop().create_task(self.navegar(mapa))
        await self._arrancar("procesar", orden_procesar(self.repo, bolsa, mapa), proc_info={"mapa": mapa, "ultima_linea": ""}, al_salir=listo)

    async def terminar_grabacion(self, guardar):
        if self._modo != "grabar":
            raise ValueError("No se está grabando ningún recorrido")
        nombre = self._grab["nombre"]
        await self._parar_actual()
        if guardar:
            await self.procesar(nombre, nombre)
        else:
            shutil.rmtree(self.bolsas / nombre, ignore_errors=True)
            self._ir_a_reposo(None)

    async def parar_todo(self):
        await self._parar_actual()
        self._ir_a_reposo(None)

    # ------------------------------------------------------------------ machinery
    def _ir_a_reposo(self, error):
        self._modo, self._mapa, self._grab, self._proc_info, self._error = "reposo", None, None, None, error

    async def _salio_sin_pedirlo(self, rc):
        self._ir_a_reposo(self._error or f"El proceso terminó con código {rc}")

    async def _arrancar(self, modo, args, mapa=None, grab=None, proc_info=None, al_salir=None):
        await self._parar_actual()
        self._modo, self._error = "cambiando", None
        t_end = self._reloj() + self.espera_docker
        while not await self._docker_libre():
            if self._reloj() >= t_end:
                return self._ir_a_reposo("La placa sigue ocupada con otro proceso (docker ps no está vacío)")
            await asyncio.sleep(min(0.5, self.espera_docker / 4))
        proc = await self._lanzar(args)
        t0 = self._reloj()
        self._proc, self._modo, self._mapa = proc, modo, mapa
        self._grab = grab and {**grab, "t0": t0}
        self._proc_info = proc_info and {**proc_info, "t0": t0}
        self._tarea = asyncio.get_running_loop().create_task(self._vigilar(proc, al_salir))

    async def _vigilar(self, proc, al_salir):
        async for line in proc.lineas():
            if not line:
                continue
            if line.startswith("FAIL:"):
                self._error = line
            elif self._grab and line.startswith("STILL:"):
                self._grab["fase"] = "quieta"
            elif self._grab and line.startswith("GO:"):
                self._grab["fase"] = "moviendo"
            if self._proc_info is not None:
                self._proc_info["ultima_linea"] = line
        rc = await proc.esperar()
        if self._parando or proc is not self._proc:
            return
        self._proc = self._tarea = None
        if rc in (0, 130) and al_salir is not None:
            await al_salir(rc)
        elif rc not in (0, 130):
            self._ir_a_reposo(self._error or f"El proceso terminó con código {rc}")

    async def _parar_actual(self):
        proc, tarea = self._proc, self._tarea
        if proc is None:
            return
        self._parando = True
        try:
            for sig in (signal.SIGINT, signal.SIGTERM):
                proc.senal(sig)
                try:
                    await asyncio.wait_for(asyncio.shield(tarea), self.espera_senal)
                    break
                except asyncio.TimeoutError:
                    continue
        finally:
            self._proc = self._tarea = None
            self._parando = False
