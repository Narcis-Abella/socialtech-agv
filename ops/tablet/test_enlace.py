"""Checks of enlace.EnlaceRos (the server's TCP link to tablet_bridge, JSON lines on 127.0.0.1): a fake bridge on a local port, no ROS."""
import asyncio
import json

import enlace


def test_enlace_ros_ida_y_vuelta():
    async def run():
        recibido = []
        listo = asyncio.Event()

        async def bridge(reader, writer):
            writer.write(json.dumps({"ubicacion": "ok", "motivo": "confirmed", "pose": None, "viaje": None, "bateria": None, "parada": False}).encode() + b"\n")
            await writer.drain()
            while line := await reader.readline():
                recibido.append(json.loads(line))
                if any(m.get("orden") == "parar" for m in recibido) and any(m.get("orden") == "latido" for m in recibido):
                    listo.set()
            writer.close()                      # else wait_closed() below waits for this side for ever (python 3.12 on the board)

        srv = await asyncio.start_server(bridge, "127.0.0.1", 0)
        port = srv.sockets[0].getsockname()[1]
        e = enlace.EnlaceRos("127.0.0.1", port, latido_s=0.05, reintento_s=0.05)
        e.iniciar()
        for _ in range(100):
            if e.conectado and e.ultimo():
                break
            await asyncio.sleep(0.01)
        assert e.conectado and e.ultimo()["ubicacion"] == "ok"
        e.enviar({"orden": "parar"})
        await asyncio.wait_for(listo.wait(), 2)
        assert {"orden": "parar"} in recibido
        await e.cerrar()
        srv.close()
        await srv.wait_closed()
    asyncio.run(run())


def test_sin_bridge_no_hay_estado_y_reintenta():
    async def run():
        srv = await asyncio.start_server(lambda r, w: None, "127.0.0.1", 0)
        port = srv.sockets[0].getsockname()[1]
        srv.close()
        await srv.wait_closed()                 # nothing listens on that port now
        e = enlace.EnlaceRos("127.0.0.1", port, latido_s=0.05, reintento_s=0.05)
        e.iniciar()
        await asyncio.sleep(0.2)
        assert not e.conectado and e.ultimo() is None
        e.enviar({"orden": "parar"})            # dropped, not queued for later: a stale stop must not fire minutes after
        await e.cerrar()
    asyncio.run(run())
