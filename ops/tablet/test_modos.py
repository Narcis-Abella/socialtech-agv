"""Checks of modos (switching the board between idle, recording, processing and navigating with the ops/ scripts): no board, no docker.
The scripts are replaced by FakeProc, which plays lines the test feeds it and exits when told or when it gets the Ctrl-C a person would type."""
import asyncio
import signal
from pathlib import Path

import modos

REPO = Path("/repo")


class FakeProc:
    def __init__(self, args, log, rc_on_int=130):
        self.args, self.log, self.rc_on_int = args, log, rc_on_int
        self.q = asyncio.Queue()
        self.done = asyncio.Event()
        self.rc = None
        self.signals = []

    def feed(self, *lines):
        for line in lines:
            self.q.put_nowait(line)

    def exit(self, rc):
        self.q.put_nowait(rc)

    async def lineas(self):
        while True:
            item = await self.q.get()
            if isinstance(item, int):
                self.rc = item
                self.done.set()
                return
            yield item

    def senal(self, sig):
        self.signals.append(sig)
        self.log.append(("signal", self.args[-1], sig))
        if sig == signal.SIGINT:
            self.exit(self.rc_on_int)

    async def esperar(self):
        await self.done.wait()
        return self.rc


class World:
    def __init__(self, docker_free=True):
        self.log, self.procs = [], []
        self.docker_free = docker_free

    async def lanzar(self, args):
        p = FakeProc(args, self.log)
        self.log.append(("launch", args))
        self.procs.append(p)
        return p

    async def docker_libre(self):
        self.log.append(("docker",))
        return self.docker_free

    def modos(self, tmp_path, **kw):
        return modos.Modos(REPO, tmp_path / "maps", bolsas=tmp_path / "bags", lanzar=self.lanzar, docker_libre=self.docker_libre, **kw)


async def settle():
    for _ in range(20):
        await asyncio.sleep(0)


def test_ordenes_exactas():
    assert modos.orden_navegar(REPO, "Planta 0") == ["env", "PROD=1", "NAV=1", "BASE=1", "TABLET=1", "/repo/ops/nav_live.sh", "Planta 0"]
    assert modos.orden_grabar(REPO, "aula") == ["env", "VISTA=1", "/repo/ops/record_bag.sh", "aula"]
    assert modos.orden_procesar(REPO, "aula", "Aula") == ["/repo/ops/make_map.sh", "aula", "Aula"]



def test_bolsas_de_bag_dir(tmp_path, monkeypatch):
    """The recordings go where ops/record_bag.sh and ops/make_map.sh put and look for them: BAG_DIR when it is set."""
    monkeypatch.setenv("BAG_DIR", str(tmp_path / "b"))
    assert modos.Modos(REPO, tmp_path).bolsas == tmp_path / "b"
    monkeypatch.delenv("BAG_DIR")
    assert modos.Modos(REPO, tmp_path).bolsas.parts[-2:] == ("rosbags", "records")

def test_grabar_fases_still_go(tmp_path):
    async def run():
        w = World()
        m = w.modos(tmp_path)
        await m.grabar("aula")
        p = w.procs[-1]
        assert m.estado["modo"] == "grabar"
        p.feed("recording /bags/aula (Ctrl-C to stop)", "STILL: recording. Do NOT touch or move the robot for 5s")
        await settle()
        assert m.estado["grabacion"]["fase"] == "quieta" and m.estado["grabacion"]["nombre"] == "aula"
        p.feed("GO: you can move the robot now. Ctrl-C ends the recording.")
        await settle()
        assert m.estado["grabacion"]["fase"] == "moviendo"
        await m.parar_todo()
    asyncio.run(run())


def test_fallo_vuelve_a_reposo_con_error(tmp_path):
    async def run():
        w = World()
        m = w.modos(tmp_path)
        await m.navegar("Planta 0")
        assert m.estado["modo"] == "navegar" and m.estado["mapa"] == "Planta 0"
        p = w.procs[-1]
        p.feed("FAIL: Livox 192.168.1.126 does not answer: power or ethernet cable")
        p.exit(1)
        await settle()
        assert m.estado["modo"] == "reposo"
        assert m.estado["error"] == "FAIL: Livox 192.168.1.126 does not answer: power or ethernet cable"
    asyncio.run(run())


def test_salida_sin_fail_tambien_vuelve_a_reposo(tmp_path):
    async def run():
        w = World()
        m = w.modos(tmp_path)
        await m.navegar("Planta 0")
        w.procs[-1].exit(2)
        await settle()
        assert m.estado["modo"] == "reposo" and "2" in m.estado["error"]
    asyncio.run(run())


def test_cambio_de_modo_para_antes_el_anterior(tmp_path):
    async def run():
        w = World()
        m = w.modos(tmp_path)
        await m.navegar("Planta 0")
        await m.grabar("aula")
        kinds = [e[0] for e in w.log]
        assert kinds == ["docker", "launch", "signal", "docker", "launch"]
        assert w.log[2] == ("signal", "Planta 0", signal.SIGINT)
        assert m.estado["modo"] == "grabar" and m.estado["error"] is None
        await m.parar_todo()
    asyncio.run(run())


def test_docker_ocupado_da_error(tmp_path):
    async def run():
        w = World(docker_free=False)
        m = w.modos(tmp_path, espera_docker=0.05)
        await m.navegar("Planta 0")
        assert m.estado["modo"] == "reposo"
        assert m.estado["error"].startswith("La placa sigue ocupada")
        assert not any(e[0] == "launch" for e in w.log)
    asyncio.run(run())


def test_terminar_grabacion_procesa_y_luego_navega(tmp_path):
    async def run():
        w = World()
        m = w.modos(tmp_path)
        await m.grabar("aula")
        await m.terminar_grabacion(True)
        assert w.procs[-1].args == ["/repo/ops/make_map.sh", "aula", "aula"]
        assert m.estado["modo"] == "procesar" and m.estado["procesado"]["mapa"] == "aula"
        w.procs[-1].feed("Voxel-SLAM replay 1/2")
        await settle()
        assert m.estado["procesado"]["ultima_linea"] == "Voxel-SLAM replay 1/2"
        w.procs[-1].exit(0)
        await settle()
        assert w.procs[-1].args == modos.orden_navegar(REPO, "aula")
        assert m.estado["modo"] == "navegar" and m.estado["mapa"] == "aula"
        await m.parar_todo()
    asyncio.run(run())


def test_descartar_borra_la_bolsa(tmp_path):
    async def run():
        (tmp_path / "bags" / "aula").mkdir(parents=True)
        (tmp_path / "bags" / "aula" / "aula_0.mcap").write_bytes(b"x")
        w = World()
        m = w.modos(tmp_path)
        await m.grabar("aula")
        await m.terminar_grabacion(False)
        assert not (tmp_path / "bags" / "aula").exists()
        assert m.estado["modo"] == "reposo"
        assert len(w.procs) == 1
    asyncio.run(run())


def test_terminar_sin_grabar_es_error(tmp_path):
    async def run():
        m = World().modos(tmp_path)
        try:
            await m.terminar_grabacion(True)
        except ValueError as e:
            assert "grabando" in str(e)
        else:
            raise AssertionError("expected ValueError")
    asyncio.run(run())


def test_sigterm_si_no_para_con_ctrl_c(tmp_path):
    async def run():
        w = World()
        m = w.modos(tmp_path, espera_senal=0.05)
        await m.navegar("Planta 0")
        p = w.procs[-1]
        p.rc_on_int = None                     # ignores Ctrl-C
        p.senal = lambda sig: (p.signals.append(sig), p.exit(143) if sig == signal.SIGTERM else None)
        await m.parar_todo()
        assert p.signals == [signal.SIGINT, signal.SIGTERM]
        assert m.estado["modo"] == "reposo"
    asyncio.run(run())


def test_pty_de_verdad_y_ctrl_c(tmp_path):
    """The real launcher: a shell on a pseudo-terminal prints like record_bag.sh, then Ctrl-C (byte 0x03) stops it as it would stop the script."""
    async def run():
        script = tmp_path / "rec.sh"
        script.write_text("#!/bin/sh\necho 'STILL: recording'\necho 'GO: move'\nwhile true; do sleep 0.1; done\n")
        script.chmod(0o755)
        async def free():
            return True
        m = modos.Modos(REPO, tmp_path, bolsas=tmp_path / "bags", docker_libre=free, espera_senal=3.0)
        m._lanzar = lambda args: modos.lanzar_en_pty([str(script)])
        await m.grabar("aula")
        for _ in range(100):
            if m.estado["grabacion"] and m.estado["grabacion"]["fase"] == "moviendo":
                break
            await asyncio.sleep(0.02)
        assert m.estado["grabacion"]["fase"] == "moviendo"
        t0 = asyncio.get_running_loop().time()
        await m.terminar_grabacion(False)
        assert asyncio.get_running_loop().time() - t0 < 2.0       # stopped by the Ctrl-C itself, not by the SIGTERM 3 s later
        assert m.estado["modo"] == "reposo" and m.estado["error"] is None
    asyncio.run(run())
