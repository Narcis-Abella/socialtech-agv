"""The fake robot behind `tablet_host.py --simulado`: the tablet and the server run on a laptop with no board, no ROS and no docker.

crear_mapa_demo() writes a map like ops/make_map.sh does (map.pgm, map.yaml, places.yaml): the floor of the clickable prototype, a corridor and seven rooms,
1000 x 600 pixels at 0.05 m (50 x 30 m), origin [0, 0]. EnlaceFalso stands where tablet_bridge stands (same orders, same state): the chair localizes in
3.5 s, drives at 0.5 m/s x 6 along the corridor to the goal, stops on "parar" and obeys the `sim` orders of the prototype's buttons. ModosFalsos stands where
modos.Modos stands: a recording that is "quieta" for 5 s, a processing of 6 s that leaves a new map (the demo floor without places). Both advance with the
clock they are given, lazily, when someone reads their state: no task of their own, so a fake clock drives them in tests.

With `--demo FOLDER` (copiar_demo) the floor is a real map instead, and a recording plays its real mapping run back with the plan appearing (repeticion.py)."""
import math
import shutil
from pathlib import Path

import mapas
import repeticion

RES = 0.05
W, H = 1000, 600
DEMO = "Planta_0_IQS"
VELOCIDAD = 0.5            # m/s, the robot's (nav2 desired_linear_vel 0.6, profile "normal" 0.5)
ACELERADO = 6              # the prototype ran the chair 6 times faster than life
LUGARES_PX = [("Recepción", 150, 150), ("Aula 3", 380, 150), ("Laboratorio", 620, 150), ("Ascensor", 850, 150),
              ("Cafetería", 220, 460), ("Baños", 480, 460), ("Biblioteca", 760, 460)]
PASILLO_PX = 300


def _m(px, py):
    return round(px * RES, 6), round((H - py) * RES, 6)


def _px(x, y):
    return x / RES, H - y / RES


def _muros():
    segs = [(40, 40, 960, 40), (960, 40, 960, 560), (960, 560, 40, 560), (40, 560, 40, 40)]
    for y, gaps in ((250, (150, 380, 620, 850)), (350, (220, 480, 760))):
        x = 40
        for c in gaps:
            segs.append((x, y, c - 30, y))
            x = c + 30
        segs.append((x, y, 960, y))
    segs += [(x, 40, x, 250) for x in (260, 500, 740)] + [(x, 350, x, 560) for x in (400, 560)]
    return segs


def crear_mapa_demo(raiz):
    d = Path(raiz) / DEMO
    d.mkdir(parents=True, exist_ok=True)
    img = bytearray([205]) * (W * H)
    for r in range(40, 561):
        img[r * W + 40:r * W + 961] = bytes([254]) * 921
    for x1, y1, x2, y2 in _muros():
        for r in range(min(y1, y2) - 2, max(y1, y2) + 3):
            for c in range(min(x1, x2) - 2, max(x1, x2) + 3):
                img[r * W + c] = 0
    (d / "map.pgm").write_bytes(b"P5\n%d %d\n255\n" % (W, H) + bytes(img))
    (d / "map.yaml").write_text(f"image: map.pgm\nmode: trinary\nresolution: {RES}\norigin: [0.0, 0.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    lines = "".join(f'- {{name: "{n}", x: {_m(px, py)[0]!r}, y: {_m(px, py)[1]!r}, yaw: 0.0}}\n' for n, px, py in LUGARES_PX)
    (d / "places.yaml").write_text(lines, encoding="utf-8")
    return DEMO


def copiar_demo(raiz, carpeta):
    """A map of ops/make_map.sh as the demo map: what the tablet reads of it, not the SLAM run."""
    d = Path(raiz) / Path(carpeta).name
    d.mkdir(parents=True, exist_ok=True)
    for f in ("map.pgm", "map.yaml", "places.yaml"):
        if (Path(carpeta) / f).exists() and not (d / f).exists():
            shutil.copy(Path(carpeta) / f, d / f)
    return d.name


def _ruta(desde, hasta):
    """Corridor route of the prototype, in metres: out of the room to the corridor, along it, into the goal's room."""
    (ax, ay), (bx, by) = _px(*desde), _px(*hasta)
    pts = [(ax, ay)]
    if not 255 <= ay <= 345:
        pts.append((ax, PASILLO_PX))
    pts.append((bx, PASILLO_PX))
    pts.append((bx, by))
    out = [hasta if i == len(pts) - 1 else _m(px, py) for i, (px, py) in enumerate(pts)]
    clean = [out[0]]
    for p in out[1:]:
        if math.dist(p, clean[-1]) > 1e-6:
            clean.append(p)
    return clean[1:]


class EnlaceFalso:
    def __init__(self, reloj, inicio=(7.5, 22.5, 0.0), planear=_ruta, acelerado=ACELERADO):
        self.reloj, self._planear, self.velocidad = reloj, planear, VELOCIDAD * acelerado
        self.conectado = True
        self._t0 = self._t = reloj()
        self.pose = {"x": inicio[0], "y": inicio[1], "yaw": inicio[2]}
        self._ruta, self._viaje, self.parada = [], None, False
        self._esperar_hasta = -math.inf
        self._perdida_desde = None
        self.voltios = 25.6
        self.sin_vista = False

    def reiniciar(self):
        self._t0 = self._t = self.reloj()
        self._ruta, self._viaje, self.parada, self._perdida_desde = [], None, False, None

    def _ubicacion(self, t):
        if self._perdida_desde is not None:
            dt = t - self._perdida_desde
            if dt < 1.0:
                return "perdida", "needs_operator:gn_lost"
            if dt < 4.0:
                return "ubicandose", "gn_lost"
            self._perdida_desde = None
            return "ok", "confirmed"
        return ("ubicandose", "startup") if t - self._t0 < 3.5 else ("ok", "confirmed")

    def _restante(self):
        pts = [(self.pose["x"], self.pose["y"])] + self._ruta
        return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))

    def _avanzar(self, t):
        desde, self._t = max(self._t, self._esperar_hasta), t
        if self._viaje in (None, "fallido") or self.parada or self._ubicacion(t)[0] != "ok":
            return
        if t < self._esperar_hasta:
            self._viaje = "esperando"
            return
        self._viaje = "en_camino"
        d = max(0.0, t - desde) * self.velocidad
        while d > 0 and self._ruta:
            tx, ty = self._ruta[0]
            dx, dy = tx - self.pose["x"], ty - self.pose["y"]
            seg = math.hypot(dx, dy)
            if seg > 0:
                self.pose["yaw"] = math.atan2(dy, dx)
            if d >= seg:
                self.pose["x"], self.pose["y"] = tx, ty
                self._ruta.pop(0)
                d -= seg
            else:
                self.pose["x"] += dx / seg * d
                self.pose["y"] += dy / seg * d
                d = 0
        if not self._ruta:
            self._viaje = "llegado"

    def enviar(self, msg):
        t = self.reloj()
        self._avanzar(t)
        o = msg.get("orden")
        if o == "ir_a":
            self._ruta = self._planear((self.pose["x"], self.pose["y"]), (float(msg["x"]), float(msg["y"])))
            self._viaje = "en_camino"
        elif o == "cancelar":
            self._ruta, self._viaje = [], None
        elif o == "parar":
            self._ruta, self._viaje, self.parada = [], None, True
        elif o == "soltar_parada":
            self.parada = False
        elif o == "sim":
            que = msg.get("que")
            if que == "obstaculo":
                self._esperar_hasta = t + 3.5
            elif que == "perdida":
                self._perdida_desde = t
                self._ruta, self._viaje = [], None
            elif que == "bateria":
                self.voltios = 22.9
            elif que == "sin_vista":
                self.sin_vista = True
            elif que == "fallo" and self._viaje is not None:      # Nav2 gives up on the goal
                self._ruta, self._viaje = [], "fallido"
            elif que == "llevar":                                  # the remote a real chair has: set it where the places screen was tapped
                x, y = float(msg["x"]), float(msg["y"])
                yaw = math.atan2(y - self.pose["y"], x - self.pose["x"]) if (x, y) != (self.pose["x"], self.pose["y"]) else self.pose["yaw"]
                self.pose = {"x": x, "y": y, "yaw": yaw}

    def ultimo(self):
        t = self.reloj()
        self._avanzar(t)
        ub, motivo = self._ubicacion(t)
        viaje = None
        if self._viaje is not None:
            m = self._restante() if self._viaje != "llegado" else 0.0
            ruta = [[self.pose["x"], self.pose["y"]]] + [list(p) for p in self._ruta] if self._ruta else []
            viaje = {"estado": self._viaje, "metros_restantes": round(m, 2), "segundos_restantes": round(m / VELOCIDAD, 1), "ruta": ruta}
        return {"ubicacion": ub, "motivo": motivo, "pose": dict(self.pose) if ub == "ok" else None, "viaje": viaje,
                "bateria": {"voltios": self.voltios, "porcentaje": None}, "parada": self.parada}


class ModosFalsos:
    FASES = ["Comprobando la grabación…", "Calculando la forma del sitio (Voxel-SLAM)…", "Quitando lo que se movía…",
             "Dibujando el plano para navegar…", "Preparando la ubicación automática…"]

    def __init__(self, raiz, reloj, enlace=None, demo=DEMO, rep=None):
        self.raiz, self.reloj, self.enlace, self.demo, self.rep = Path(raiz), reloj, enlace, demo, rep
        self.bolsas = self.raiz / ".bolsas"
        self._modo, self._mapa, self._nombre, self._t0, self._error = "reposo", None, None, 0.0, None

    @property
    def estado(self):
        t = self.reloj()
        if self._modo == "procesar" and t - self._t0 >= 6:
            nuevo = self.raiz / self._nombre
            shutil.copytree(self.raiz / self.demo, nuevo, ignore=shutil.ignore_patterns("places.yaml"))
            self._entrar("navegar", self._nombre)
        dt = round(t - self._t0)
        g = {"nombre": self._nombre, "segundos": dt, "fase": "quieta" if t - self._t0 < 5 else "moviendo"} if self._modo == "grabar" else None
        p = {"mapa": self._nombre, "segundos": dt, "ultima_linea": self.FASES[min(4, int((t - self._t0) / 1.2))]} if self._modo == "procesar" else None
        return {"modo": self._modo, "mapa": self._mapa, "grabacion": g, "procesado": p, "error": self._error}

    def _segundos(self, t):
        """Seconds into the replayed recording: the chair stays still the first 5 s (the still phase), then goes ACELERADO times faster."""
        return max(0.0, t - self._t0 - 5) * repeticion.ACELERADO

    def vista(self, t):
        """The live view's message now (vista_mapeo sends one per FAST-LIO2 scan, 10 a second; tablet_host asks at that beat): only with --demo, while
        recording, 2 s after the start (FAST-LIO2 levelling) and unless the view was cut off on purpose ({"orden": "sim", "que": "sin_vista"})."""
        if self._modo != "grabar" or not self.rep or t - self._t0 < 2 or getattr(self.enlace, "sin_vista", False):
            return None
        return self.rep.barrido(self._segundos(t))

    def _entrar(self, modo, mapa=None):
        self._modo, self._mapa, self._t0, self._error = modo, mapa, self.reloj(), None
        if modo == "navegar" and self.enlace is not None:
            self.enlace.reiniciar()

    async def navegar(self, mapa):
        mapas.carpeta(self.raiz, mapa)
        self._entrar("navegar", mapa)

    async def grabar(self, nombre):
        self._nombre = nombre
        if self.enlace is not None:
            self.enlace.sin_vista = False
        self._entrar("grabar")

    async def terminar_grabacion(self, guardar):
        if self._modo != "grabar":
            raise ValueError("No se está grabando ningún recorrido")
        if guardar and self.rep and self.enlace is not None:
            self.enlace.pose = self.rep.pose_en(self._segundos(self.reloj()))          # the chair is where the recording left it
        self._entrar("procesar" if guardar else "reposo")

    async def procesar(self, bolsa, mapa):
        self._nombre = mapa
        self._entrar("procesar")

    async def parar_todo(self):
        self._entrar("reposo")
