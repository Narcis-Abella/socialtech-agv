"""The tablet server's decisions, without the network: which orders from the tablet are allowed now, what goes to tablet_bridge, and the state the tablet
draws. tablet_host.py owns the sockets and calls manejar() for each order, estado()/mapas_msg() to broadcast, and tick() every 0.1 s.

Every tablet connected (two iPads, two tabs) sees the same state and the last order wins; there is one heartbeat clock, renewed by any of them. A trip that
is under way (en_camino or esperando) and hears no heartbeat for 1.5 s is stopped: the bridge gets "parar", once, and the error says why. A paused trip
remembers its goal, so "seguir" (and "Seguir" after a STOP) sends the same goal again from wherever the chair is.

The chair's shared state (estado()["silla"]), for the call page (/llamar) on other devices: a trip under way is "buscando" (a call) or "transportando"
(asked from the chair's tablet); then "ocupada" until someone presses "Dejar la silla libre"; else "no_disponible" with its reason, or "libre". A trip asked
from the chair's tablet takes the chair at once (someone is sitting on it), a call takes it on arrival. "Ocupada" is kept in <maps>/.silla across restarts.

Map folders: a new map's folder name is made from what the person typed (accents dropped, spaces to _, nothing else but letters, digits, _ . -), because
ops/record_bag.sh refuses any other bag name and the bag and the map share it. The tablet shows the _ as spaces."""
import asyncio
import json
import math
import re
import time
import unicodedata
from pathlib import Path

import lugares
import mapas
import rutas

MAX_NOMBRE_MAPA = 40
SIN_LATIDO_S = 1.5
ANUNCIO_S = 1.0          # the bridge reports every 0.2 s: a trip just ordered is shown under way this long without its first report
VELOCIDAD_M_S = 0.4      # the chair's average speed until it has driven MIDE_S under way (Nav2 allows 0.6 m/s; doors and turns slow it)
MIDE_S = 10.0
CERCA_M = 3.0            # "from X": the saved place nearest the start, this close at most
EN_MARCHA = ("en_camino", "esperando")
ERROR_SIN_TABLET = "Se perdió la conexión con la tablet: silla parada"
ARGS = {"ir_a": ("lugar",), "empezar_mapeado": ("nombre", "pin"), "guardar_lugar": ("nombre",), "borrar_lugar": ("nombre",),
        "usar_mapa": ("mapa",), "borrar_mapa": ("mapa", "pin"), "sim": ("que",), "comprobar_pin": ("pin",),
        "estimar": ("x", "y"), "llamar": ("x", "y", "aparato"), "cancelar_llamada": ("aparato",)}
SILLA_LIBRE = {"ocupada": False, "aparato": None, "a": None}
NO_LLEGA = "Ahí no puede llegar"
NO_ES_TUYA = "Esta llamada no es tuya"


def _mirando(ruta):
    """The heading of a route's last stretch: arriving facing the way it came."""
    (x0, y0), (x1, y1) = ruta[-2:]
    return math.atan2(y1 - y0, x1 - x0)


class Rechazo(Exception):
    """An order refused: its text goes to the tablet as is."""


def carpeta_de_mapa(nombre):
    s = unicodedata.normalize("NFKD", nombre or "").encode("ascii", "ignore").decode()
    s = re.sub(r"\s+", "_", s.strip())
    s = re.sub(r"[^A-Za-z0-9_.-]", "", s)
    s = re.sub(r"_+", "_", s).strip("_.")
    return s[:MAX_NOMBRE_MAPA]


class Tablet:
    def __init__(self, modos, enlace, raiz_mapas, pin, reloj=time.monotonic, simulado=False):
        self.modos, self.enlace, self.raiz = modos, enlace, Path(raiz_mapas)
        self.pin, self.reloj, self.simulado = str(pin), reloj, simulado
        self.version_mapas = 0
        self._lugar = None            # the name of the trip under way or paused: a saved place, or where a call goes
        self._destino = None          # its goal (x, y, yaw)
        self._tipo = self._aparato = self._origen = None     # "llamada" | "transporte"; the calling device; the saved place it started near
        self._terminado = False       # its end (arrived or failed) already counted
        self._pausado = False
        self._t_latido = None
        self._parada_por_latido = False
        self._error = None
        self._visto_en_marcha = False   # the bridge reported this trip under way at least once
        self._mapa_viaje = None
        self._t_viaje = None            # when the trip was ordered, until the bridge first reports one
        self._ultimo_mapa = (self.raiz / ".ultimo").read_text().strip() if (self.raiz / ".ultimo").exists() else None
        try:
            self._silla = {**SILLA_LIBRE, **json.loads((self.raiz / ".silla").read_text())}
        except (OSError, ValueError):
            self._silla = dict(SILLA_LIBRE)
        self._metros = self._segundos = 0.0     # driven under way, to measure the average speed
        self._plano = (None, None)              # ((map, map.pgm's mtime), its rutas.Rutas), for estimar and llamar
        self._pose_ant = None

    # ------------------------------------------------------------------ state
    def _bridge(self):
        m = self.modos.estado
        b = self.enlace.ultimo() if m["modo"] == "navegar" else None
        return b or {}

    def _v(self, b):
        """The bridge's trip; not the last trip's end, which it still reports for some tenths after a new order."""
        v = b.get("viaje")
        if v is not None and v.get("estado") not in EN_MARCHA and self._t_viaje is not None and self.reloj() - self._t_viaje <= ANUNCIO_S:
            return None
        return v

    def _viaje(self, b):
        v = self._v(b)
        if self._lugar is None:
            return None
        de = {"lugar": self._lugar, "tipo": self._tipo, "origen": self._origen}
        if self._pausado or v is None:
            if not self._pausado and (self._t_viaje is None or self.reloj() - self._t_viaje > ANUNCIO_S):
                return None
            return {**de, "estado": "pausado" if self._pausado else "en_camino", "metros_restantes": None, "segundos_restantes": None, "ruta": []}
        return {**de, "estado": v["estado"], "metros_restantes": v.get("metros_restantes"),
                "segundos_restantes": v.get("segundos_restantes"), "ruta": v.get("ruta", [])}

    def _revisar_viaje(self):
        m = self.modos.estado
        if self._lugar is not None and (m["modo"] != "navegar" or m["mapa"] != self._mapa_viaje):
            self._lugar, self._pausado, self._visto_en_marcha = None, False, False     # a trip belongs to one navigation run on one map
            return
        v = self._v(self._bridge())
        if v is not None:
            self._t_viaje = None
        if self._lugar is not None and not self._pausado:
            if v is not None and v.get("estado") in EN_MARCHA:
                self._visto_en_marcha = True
            elif v is not None:
                self._visto_en_marcha = False         # arrived or failed: over, it must not come back as paused
                if not self._terminado:
                    self._terminado = True
                    if v.get("estado") == "llegado":
                        self._poner_silla(True, self._aparato, self._lugar)
            elif self._visto_en_marcha:
                self._pausado = True              # cut from outside (the supervisor holding Nav2): kept, so "seguir" can take it up again

    def _poner_silla(self, ocupada, aparato=None, a=None):
        self._silla = {"ocupada": ocupada, "aparato": aparato, "a": a}
        try:
            (self.raiz / ".silla").write_text(json.dumps(self._silla) + "\n")
        except OSError:
            pass          # kept in memory: this runs inside tick(), and the heartbeat watchdog must not die over a file (only a restart would forget it)

    def _no_disponible(self, b):
        m = self.modos.estado
        if m["modo"] != "navegar" or not m["mapa"]:
            return "La silla no está en modo navegar"
        if not getattr(self.enlace, "conectado", b != {}):
            return "No hay conexión con la silla"
        if b.get("parada"):
            return "La silla está parada"
        if b.get("ubicacion") != "ok" or b.get("pose") is None:
            return "La silla no sabe dónde está"
        return ""

    def _estado_silla(self, b, viaje):
        s = {"estado": "libre", "motivo": "", "de": None, "a": None, "aparato": None, "queda_s": None}
        if viaje and viaje["estado"] in (*EN_MARCHA, "pausado"):
            s.update(estado="buscando" if self._tipo == "llamada" else "transportando", de=self._origen, a=self._lugar, aparato=self._aparato)
            if viaje["estado"] in EN_MARCHA and viaje["metros_restantes"] is not None:      # the time left: "llega en" for whoever called, "libre en" for the rest
                seg = viaje["segundos_restantes"] or 0.0
                s["queda_s"] = seg if seg > 0 else viaje["metros_restantes"] / self.velocidad()
        elif self._silla["ocupada"]:
            s.update(estado="ocupada", a=self._silla["a"], aparato=self._silla["aparato"])
        elif motivo := self._no_disponible(b):
            s.update(estado="no_disponible", motivo=motivo)
        return s

    def velocidad(self):
        """The chair's average speed under way (m/s), measured over every trip since the server started."""
        return self._metros / self._segundos if self._segundos >= MIDE_S else VELOCIDAD_M_S

    def _cercano(self, mapa, x, y):
        sitios = [(math.hypot(p["x"] - x, p["y"] - y), p["nombre"]) for p in lugares.leer(mapas.carpeta(self.raiz, mapa))]
        d, nombre = min(sitios, default=(math.inf, None))
        return nombre if d <= CERCA_M else None

    def estado(self):
        self._revisar_viaje()
        m, b = self.modos.estado, self._bridge()
        viaje = self._viaje(b)
        return {"tipo": "estado", "modo": m["modo"], "mapa": m["mapa"], "ros": bool(getattr(self.enlace, "conectado", b != {})),
                "ubicacion": b.get("ubicacion", "desconocida"), "motivo": b.get("motivo", ""), "pose": b.get("pose"),
                "viaje": viaje, "bateria": b.get("bateria"), "parada": bool(b.get("parada", False)),
                "grabacion": m["grabacion"], "procesado": m["procesado"], "error": self._error or m["error"], "silla": self._estado_silla(b, viaje),
                "simulado": self.simulado}

    def mapas_msg(self):
        return {"tipo": "mapas", "mapas": mapas.listar(self.raiz)}

    def _en_marcha(self):
        v = self._bridge().get("viaje")
        return self._lugar is not None and not self._pausado and v is not None and v.get("estado") in EN_MARCHA

    def _hay_viaje(self):
        return self._lugar is not None and (self._pausado or self._en_marcha())

    def _anotar_ultimo(self, mapa):
        if mapa and mapa != self._ultimo_mapa:
            (self.raiz / ".ultimo").write_text(mapa + "\n")
            self._ultimo_mapa = mapa
            self.version_mapas += 1

    # ------------------------------------------------------------------ orders
    async def manejar(self, msg):
        nombre = msg.get("orden")
        try:
            for a in ARGS.get(nombre, ()):
                if a not in msg or msg[a] in (None, ""):
                    raise Rechazo(f"Falta «{a}»")
            f = getattr(self, f"_o_{nombre}", None) if isinstance(nombre, str) else None
            if f is None:
                raise Rechazo(f"Orden desconocida: {nombre}")
            extra = await f(msg) or {}
            ok, error = True, None
        except Rechazo as e:
            ok, error, extra = False, str(e), {}
        except ValueError as e:              # lugares / mapas refuse with the sentence the tablet shows
            ok, error, extra = False, str(e), {}
        return {"tipo": "respuesta", "id": msg.get("id"), "ok": ok, "error": error, **extra}

    def _pin(self, msg):
        if str(msg.get("pin")) != self.pin:
            raise Rechazo("PIN incorrecto")

    def _mapa_activo(self):
        mapa = self.modos.estado["mapa"]
        if self.modos.estado["modo"] != "navegar" or not mapa:
            raise Rechazo("La silla no está en modo navegar")
        return mapa

    def _ubicada(self):
        b = self._bridge()
        if b.get("ubicacion") != "ok" or b.get("pose") is None:
            raise Rechazo("La silla no sabe dónde está: espera a que se ubique")
        return b

    def _puede_ir(self):
        mapa = self._mapa_activo()
        if self._bridge().get("parada"):
            raise Rechazo("La silla está parada: pulsa Seguir primero")
        return mapa, self._ubicada()["pose"]

    def _mandar(self, mapa):
        """Sends the trip's goal (again, for "seguir") and starts its clocks."""
        x, y, yaw = self._destino
        self.enlace.enviar({"orden": "ir_a", "x": x, "y": y, "yaw": yaw})
        self._pausado, self._visto_en_marcha, self._mapa_viaje, self._terminado = False, False, mapa, False
        self._t_latido = self._t_viaje = self.reloj()
        self._parada_por_latido = False
        if self._error == ERROR_SIN_TABLET:
            self._error = None

    def _empezar_viaje(self, nombre, x, y, yaw, tipo, aparato=None):
        """A new trip to (x, y, yaw), shown as `nombre`: tipo "transporte" (from the chair's tablet) or "llamada" (from the call page, by `aparato`)."""
        mapa, pose = self._puede_ir()
        self._lugar, self._destino, self._tipo, self._aparato = nombre, (x, y, yaw), tipo, aparato
        self._origen = self._cercano(mapa, pose["x"], pose["y"])
        self._mandar(mapa)
        if tipo == "transporte":
            self._poner_silla(True, None, nombre)

    async def _o_comprobar_pin(self, msg):
        self._pin(msg)                                # the tablet's technician mode: unlocked only with the board's PIN

    async def _o_latido(self, msg):
        self._t_latido = self.reloj()

    async def _o_ir_a(self, msg):
        mapa, pose = self._puede_ir()
        sitio = next((p for p in lugares.leer(mapas.carpeta(self.raiz, mapa)) if p["nombre"] == msg["lugar"]), None)
        if sitio is None:
            raise Rechazo("Ese lugar no está en el mapa activo")
        yaw = sitio["yaw"]
        if yaw is None:                               # a place tapped on the plan: arriving facing the way it came, straight there if the plan has no way
            desde = (pose["x"], pose["y"])
            try:
                ruta = [desde] + await asyncio.to_thread((await self._rutas(mapa)).ruta, desde, (sitio["x"], sitio["y"]))
            except ValueError:
                ruta = [desde, (sitio["x"], sitio["y"])]
            yaw = _mirando(ruta)
        self._empezar_viaje(sitio["nombre"], sitio["x"], sitio["y"], yaw, "transporte")

    async def _o_pausar(self, msg):
        if not self._en_marcha():
            raise Rechazo("No hay ningún viaje en marcha")
        self.enlace.enviar({"orden": "cancelar"})
        self._pausado = True

    async def _o_seguir(self, msg):
        if self._lugar is None:
            raise Rechazo("No hay ningún viaje que seguir")
        self._mandar(self._puede_ir()[0])

    async def _o_cancelar(self, msg):
        self.enlace.enviar({"orden": "cancelar"})
        self._lugar, self._pausado = None, False

    async def _o_dejar_libre(self, msg):
        v = self._viaje(self._bridge())
        if v and v["estado"] in (*EN_MARCHA, "pausado"):
            raise Rechazo("Termina o cancela el viaje primero")
        self._poner_silla(False)

    # ------------------------------------------------------------------ calling the chair from another device (/llamar)
    @staticmethod
    def _punto(msg):
        try:
            p = float(msg["x"]), float(msg["y"])
        except (TypeError, ValueError):
            raise Rechazo("Ese punto no es válido") from None
        if not all(map(math.isfinite, p)):
            raise Rechazo("Ese punto no es válido")
        return p

    async def _rutas(self, mapa):
        carpeta = mapas.carpeta(self.raiz, mapa)
        clave = (mapa, (carpeta / "map.pgm").stat().st_mtime_ns)
        if self._plano[0] != clave:
            self._plano = (clave, await asyncio.to_thread(rutas.Rutas.de_carpeta, carpeta))     # seconds on a big map: off the loop, the heartbeat watchdog runs on
        return self._plano[1]

    async def _hasta(self, mapa, punto):
        """(the rutas, the point moved to where the chair fits); refuses a point it cannot reach."""
        r = await self._rutas(mapa)
        p = r.punto_libre(punto)
        if p is None:
            raise Rechazo(NO_LLEGA)
        return r, p

    def _puede_llamar(self):
        s = self.estado()["silla"]
        if s["estado"] == "buscando":
            raise Rechazo("Ya la ha llamado otra persona")
        if s["estado"] in ("ocupada", "transportando"):
            raise Rechazo("La silla está ocupada")
        if s["estado"] == "no_disponible":
            raise Rechazo(s["motivo"])
        return s

    async def _o_estimar(self, msg):
        punto = self._punto(msg)
        s = self.estado()["silla"]
        motivo = {"buscando": "Va a buscar a alguien", "ocupada": "La silla está ocupada", "no_disponible": s["motivo"]}.get(s["estado"])
        if motivo:
            return {"segundos": None, "motivo": motivo}
        mapa = self._mapa_activo()
        r, p = await self._hasta(mapa, punto)
        if s["estado"] == "libre":
            pose = self._bridge()["pose"]
            desde, antes = (pose["x"], pose["y"]), 0.0
        else:                                         # carrying someone: first to its destination, then here
            desde, antes = self._destino[:2], s["queda_s"]
        metros = await asyncio.to_thread(r.metros, desde, p)
        if metros is None:
            raise Rechazo(NO_LLEGA)
        return {"segundos": None if antes is None else antes + metros / self.velocidad(), "motivo": None}

    async def _o_llamar(self, msg):
        punto = self._punto(msg)
        self._puede_llamar()
        mapa = self._mapa_activo()
        r, p = await self._hasta(mapa, punto)
        pose = self._bridge()["pose"]
        try:
            ruta = [(pose["x"], pose["y"])] + await asyncio.to_thread(r.ruta, (pose["x"], pose["y"]), p)
        except ValueError:
            raise Rechazo(NO_LLEGA) from None
        self._puede_llamar()                          # again, with no await from here to the goal: of two calls at once, the first one wins
        yaw = _mirando(ruta)
        cerca = self._cercano(mapa, *p)
        self._empezar_viaje(f"cerca de {cerca}" if cerca else "un punto del plano", p[0], p[1], yaw, "llamada", str(msg["aparato"])[:64])

    async def _o_cancelar_llamada(self, msg):
        s, aparato = self.estado()["silla"], str(msg["aparato"])[:64]
        if s["estado"] == "buscando":
            if s["aparato"] != aparato:
                raise Rechazo(NO_ES_TUYA)
            self.enlace.enviar({"orden": "cancelar"})
            self._lugar, self._pausado = None, False
        elif s["estado"] == "ocupada" and s["aparato"]:          # "Ya no la necesito", once it has arrived
            if s["aparato"] != aparato:
                raise Rechazo(NO_ES_TUYA)
            self._poner_silla(False)
        else:
            raise Rechazo("No hay ninguna llamada")

    async def _o_parar(self, msg):
        self.enlace.enviar({"orden": "parar"})
        if self._lugar is not None:
            self._pausado = True

    async def _o_soltar_parada(self, msg):
        self.enlace.enviar({"orden": "soltar_parada"})
        self._parada_por_latido = False
        if self._error == ERROR_SIN_TABLET:
            self._error = None

    async def _o_empezar_mapeado(self, msg):
        self._pin(msg)
        if self._hay_viaje():
            raise Rechazo("Termina o cancela el viaje antes de mapear")
        carpeta = carpeta_de_mapa(msg["nombre"])
        if not carpeta:
            raise Rechazo("Pon un nombre al recinto")
        if (self.raiz / carpeta).exists() or (getattr(self.modos, "bolsas", None) and (self.modos.bolsas / carpeta).exists()):
            raise Rechazo(f"Ya hay un mapa llamado «{carpeta}»")
        await self.modos.grabar(carpeta)

    async def _o_terminar_mapeado(self, msg):
        await self.modos.terminar_grabacion(True)

    async def _o_descartar_mapeado(self, msg):
        await self.modos.terminar_grabacion(False)

    async def _o_guardar_lugar(self, msg):
        """Where the chair stands, or, with x and y, a point tapped on the plan (moved to where the chair fits; no yaw)."""
        mapa = self._mapa_activo()
        if msg.get("x") is not None:
            _, p = await self._hasta(mapa, self._punto(msg))
            lugares.guardar(mapas.carpeta(self.raiz, mapa), msg["nombre"], *p)
        else:
            pose = self._ubicada()["pose"]
            lugares.guardar(mapas.carpeta(self.raiz, mapa), msg["nombre"], pose["x"], pose["y"], pose["yaw"])
        self.version_mapas += 1

    async def _o_borrar_lugar(self, msg):
        lugares.borrar(mapas.carpeta(self.raiz, self._mapa_activo()), msg["nombre"])
        self.version_mapas += 1

    async def _o_usar_mapa(self, msg):
        if self._hay_viaje():
            raise Rechazo("Termina o cancela el viaje antes de cambiar de mapa")
        mapas.carpeta(self.raiz, msg["mapa"])        # refuses names that leave ~/maps or do not exist
        await self.modos.navegar(msg["mapa"])
        self._anotar_ultimo(msg["mapa"])

    async def _o_borrar_mapa(self, msg):
        self._pin(msg)
        if msg["mapa"] == self.modos.estado["mapa"]:
            raise Rechazo("No se puede borrar el mapa que está en uso")
        mapas.borrar(self.raiz, msg["mapa"])
        self.version_mapas += 1

    async def _o_sim(self, msg):
        if not self.simulado:
            raise Rechazo("Orden no disponible")
        if msg["que"] == "llevar":                    # the fake chair has no remote: set it where the places screen was tapped
            if self._hay_viaje():
                raise Rechazo("Termina o cancela el viaje primero")
            _, p = await self._hasta(self._mapa_activo(), self._punto(msg))
            self.enlace.enviar({"orden": "sim", "que": "llevar", "x": p[0], "y": p[1]})
        elif msg["que"] != "ninguno":
            self.enlace.enviar({"orden": "sim", "que": msg["que"]})

    # ------------------------------------------------------------------ every 0.1 s
    async def tick(self):
        m = self.modos.estado
        if m["modo"] == "navegar":
            self._anotar_ultimo(m["mapa"])
        self._revisar_viaje()
        self._medir()
        if self._en_marcha() and not self._parada_por_latido and self._t_latido is not None and self.reloj() - self._t_latido > SIN_LATIDO_S:
            self.enlace.enviar({"orden": "parar"})
            self._parada_por_latido, self._pausado = True, True
            self._error = ERROR_SIN_TABLET

    def _medir(self):
        b = self._bridge()
        v, p = b.get("viaje"), b.get("pose")
        if self._lugar is None or self._pausado or not v or v.get("estado") != "en_camino" or not p:
            self._pose_ant = None
            return
        t = self.reloj()
        if self._pose_ant is not None:
            d = math.hypot(p["x"] - self._pose_ant[1], p["y"] - self._pose_ant[2])
            if d < 1.0:                  # a jump of the localisation, not driving: left out
                self._metros, self._segundos = self._metros + d, self._segundos + t - self._pose_ant[0]
        self._pose_ant = (t, p["x"], p["y"])
