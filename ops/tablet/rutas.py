"""Routes on a map's plan: the fake chair's trips (simulado.py with --demo) and the length of the way the chair would drive to whoever calls it
(tablet_core's estimar and llamar). A rough planner of its own, not Nav2's: it knows the walls of the plan, not the people in the way."""
import heapq
import math
from pathlib import Path

import mapas
from repeticion import LIBRE, RADIO_M


class Rutas:
    """A* on a map's plan at 10 cm, walls grown by the chair's radius. meta, w, h, plano: as mapas.leer_yaml and mapas.leer_pgm give them. extra_libres:
    points (x, y) in metres that count as free (the demo passes the real run's poses: where the robot drove there is room, however narrow the door looks)."""

    def __init__(self, meta, w, h, plano, extra_libres=(), celda_m=0.1):
        res, (ox, oy) = meta["resolucion"], meta["origen"]
        self.ox, self.oy, self.c = ox, oy, celda_m
        n = max(1, round(celda_m / res))
        self.W, self.H = w // n, h // n
        muros = {((c // n), (h - 1 - r) // n) for r in range(h) for c in range(w) if plano[r * w + c] < 90}
        k = math.ceil(RADIO_M / celda_m)
        disco = [(i, j) for i in range(-k, k + 1) for j in range(-k, k + 1) if math.hypot(i, j) * celda_m <= RADIO_M]
        mal = {(x + i, y + j) for x, y in muros for i, j in disco}
        libres = {((c // n), (h - 1 - r) // n) for r in range(0, h, n) for c in range(0, w, n) if plano[r * w + c] >= LIBRE}
        self.libres = (libres - mal) | {self._en(x, y) for x, y in extra_libres}

    @classmethod
    def de_carpeta(cls, carpeta):
        """The routes of a map folder of ops/make_map.sh (map.yaml, map.pgm)."""
        carpeta = Path(carpeta)
        return cls(mapas.leer_yaml(carpeta / "map.yaml"), *mapas.leer_pgm((carpeta / "map.pgm").read_bytes()))

    def _centro(self, q):
        return self.ox + (q[0] + 0.5) * self.c, self.oy + (q[1] + 0.5) * self.c

    def punto_libre(self, p, max_m=0.5):
        """`p` if the chair fits there, else the centre of the nearest cell where it fits, at most max_m away; None if there is none."""
        c = self._en(*p)
        if c in self.libres:
            return tuple(p)
        k = math.ceil(max_m / self.c)
        cerca = [(c[0] + i, c[1] + j) for i in range(-k, k + 1) for j in range(-k, k + 1) if (c[0] + i, c[1] + j) in self.libres]
        cerca = [(math.dist(self._centro(q), p), q) for q in cerca]
        d, q = min(cerca, default=(math.inf, None))
        return self._centro(q) if d <= max_m else None

    def metros(self, desde, hasta):
        """Length of the route from `desde` to `hasta`; None if there is none."""
        try:
            pts = [tuple(desde)] + self.ruta(desde, hasta)
        except ValueError:
            return None
        return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))

    def _en(self, x, y):
        return int((x - self.ox) / self.c), int((y - self.oy) / self.c)

    def _celda(self, p):
        c = self._en(*p)
        return c if c in self.libres else min(self.libres, key=lambda q: math.dist(q, c))

    def _recta(self, a, b):
        n = max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2
        return all((round(a[0] + (b[0] - a[0]) * i / n), round(a[1] + (b[1] - a[1]) * i / n)) in self.libres for i in range(n + 1))

    def ruta(self, desde, hasta):
        a, b = self._celda(desde), self._celda(hasta)
        coste, previo, cola = {a: 0.0}, {}, [(0.0, a)]
        while cola:
            _, q = heapq.heappop(cola)
            if q == b:
                break
            for i in (-1, 0, 1):
                for j in (-1, 0, 1):
                    s = (q[0] + i, q[1] + j)
                    g = coste[q] + math.hypot(i, j)
                    if s in self.libres and g < coste.get(s, math.inf):
                        coste[s], previo[s] = g, q
                        heapq.heappush(cola, (g + math.dist(s, b), s))
        if b not in coste:
            raise ValueError("No encuentro ningún camino hasta ese lugar")
        celdas = [b]
        while celdas[-1] != a:
            celdas.append(previo[celdas[-1]])
        celdas.reverse()
        pts, i = [], 0
        while i < len(celdas) - 1:                  # the farthest cell in a straight free line, again and again
            i = next(j for j in range(len(celdas) - 1, i, -1) if j == i + 1 or self._recta(celdas[i], celdas[j]))
            pts.append((self.ox + (celdas[i][0] + 0.5) * self.c, self.oy + (celdas[i][1] + 0.5) * self.c))
        return pts[:-1] + [tuple(hasta)]
