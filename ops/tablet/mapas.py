"""The maps of ~/maps as the tablet sees them: a map is a folder with map.yaml and map.pgm (written by ops/make_map.sh), plus the places of lugares.py.
The board's host python has neither PyYAML nor Pillow, so map.yaml is read for the two keys the tablet draws with (resolution, origin) and map.pgm is turned
into a PNG with zlib alone. A deleted map is renamed to .borrado-<name>-<time>, never removed: the folder holds a SLAM run that takes minutes to redo."""
import re
import struct
import time
import zlib
from pathlib import Path

import lugares

PREFIJO_BORRADO = ".borrado-"


def leer_yaml(ruta):
    out = {}
    for line in Path(ruta).read_text(encoding="utf-8").splitlines():
        line = line.split("#", 1)[0].strip()
        if line.startswith("resolution:"):
            out["resolucion"] = float(line.split(":", 1)[1])
        elif line.startswith("origin:"):
            nums = re.findall(r"-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?", line.split(":", 1)[1])
            out["origen"] = [float(nums[0]), float(nums[1])]
        elif line.startswith("image:"):
            out["imagen"] = line.split(":", 1)[1].strip()
    return out


def leer_pgm(raw):
    """(width, height, pixels) of a binary 8-bit PGM (P5), comments allowed in the header."""
    if not raw.startswith(b"P5"):
        raise ValueError("not a binary PGM (P5)")
    fields, i = [], 2
    while len(fields) < 3:
        while raw[i:i + 1].isspace():
            i += 1
        if raw[i:i + 1] == b"#":
            i = raw.index(b"\n", i) + 1
            continue
        j = i
        while not raw[j:j + 1].isspace():
            j += 1
        fields.append(int(raw[i:j]))
        i = j
    w, h, maxval = fields
    if maxval > 255:
        raise ValueError("16-bit PGM not supported")
    data = raw[i + 1:i + 1 + w * h]
    if len(data) != w * h:
        raise ValueError("PGM shorter than its header says")
    return w, h, data


def _chunk(kind, data):
    return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)


# map_server's trinary reading of make_map.sh's PGM (occupied_thresh 0.65, free_thresh 0.196, grid2d.write_map): a pixel p is a wall when
# (255 - p) / 255 >= 0.65 (p <= 89), free when it is <= 0.196 (p >= 206), unknown otherwise (205). The tablet draws the plan over its glass, so the
# PNG is grey + alpha: walls solid black, free space clear, unknown a faint grey. The page inverts it on the dark theme.
_GA = bytes([0, 170]) * 90 + bytes([0, 0]) * (206 - 90) + bytes([0, 40]) * (256 - 206)     # like a plan: walls a soft solid tone (the route and places stand out), the floor a faint tint, the unknown left out
_BIT = bytes(b"1"[0] if p < 90 else b"0"[0] for p in range(256))


GRUPO_MIN_M = 5.0      # metres of wall in a group: the live view's rule for stray cells (web/tablet.js, GRUPO_MIN: 100 cells of 5 cm)
MARGEN_M = 0.5


def limpiar(w, h, data, res):
    """(pixels, frame) of the plan as the tablet draws it. Walls in groups of fewer than GRUPO_MIN_M (5 cm cells under 10 cm apart, as in the live view:
    reflections, things seen through a window) become free space, and the frame is [x, y, w, h] in pixels around the walls left, MARGEN_M wider
    (None with no wall). Only the picture: Nav2 and rutas.py read map.pgm as it is."""
    f = max(1, round(0.05 / res))                 # pixels per 5 cm cell
    celdas = {}
    for i, p in enumerate(data):
        if p <= 89:
            celdas.setdefault((i % w // f, i // w // f), []).append(i)
    vistas, sueltas = set(), []
    for c in celdas:
        if c in vistas:
            continue
        grupo, pila = [c], [c]
        vistas.add(c)
        while pila:
            x, y = pila.pop()
            for n in ((x + dx, y + dy) for dx in range(-2, 3) for dy in range(-2, 3)):
                if n in celdas and n not in vistas:
                    vistas.add(n)
                    grupo.append(n)
                    pila.append(n)
        if len(grupo) * f * res < GRUPO_MIN_M:        # a cell is 5 cm of wall
            sueltas += grupo
    out = bytearray(data)
    for c in sueltas:
        for i in celdas.pop(c):
            out[i] = 254
    if not celdas:
        return bytes(out), None
    m = round(MARGEN_M / res)
    x0, y0 = max(0, min(x for x, _ in celdas) * f - m), max(0, min(y for _, y in celdas) * f - m)
    x1, y1 = min(w, (max(x for x, _ in celdas) + 1) * f + m), min(h, (max(y for _, y in celdas) + 1) * f + m)
    return bytes(out), [x0, y0, x1 - x0, y1 - y0]


def cerrar(w, h, data, res):
    """The plan's walls as solid strokes: wall pixels under 10 cm apart joined (a closing, grown 5 cm then shrunk 5 cm), so a scan's dots read as a wall
    and a doorway stays open. Rows as bit masks, a bit per pixel. Only the picture."""
    r, lleno = max(1, round(0.05 / res)), (1 << w) - 1
    filas = [int(bytes(data[j * w:(j + 1) * w]).translate(_BIT)[::-1], 2) for j in range(h)]

    def crecer(fs):
        fs = [(q | q << 1 | q >> 1) & lleno for q in fs]
        return [fs[j] | (fs[j - 1] if j else 0) | (fs[j + 1] if j + 1 < h else 0) for j in range(h)]
    for _ in range(r):
        filas = crecer(filas)
    for _ in range(r):
        filas = [~q & lleno for q in crecer([~q & lleno for q in filas])]
    out = bytearray(data)
    for j, q in enumerate(filas):
        q &= ~int(bytes(data[j * w:(j + 1) * w]).translate(_BIT)[::-1], 2)     # only what the closing added
        while q:
            i = (q & -q).bit_length() - 1
            out[j * w + i] = 0
            q &= q - 1
    return bytes(out)


_planos = {}       # map.pgm -> (mtime, png, frame): cleaning a plan takes a fraction of a second, once per map


def plano(d):
    """(PNG, frame) of the map in folder d, cleaned by limpiar, its walls made solid by cerrar."""
    pgm = Path(d) / "map.pgm"
    t = pgm.stat().st_mtime_ns
    if _planos.get(str(pgm), (None,))[0] != t:
        w, h, data = leer_pgm(pgm.read_bytes())
        res = leer_yaml(Path(d) / "map.yaml")["resolucion"]
        limpio, caja = limpiar(w, h, data, res)
        _planos[str(pgm)] = (t, _png(w, h, cerrar(w, h, limpio, res)), caja)
    return _planos[str(pgm)][1:]


def pgm_a_png(pgm):
    return _png(*leer_pgm(pgm))


def _png(w, h, data):
    table = [_GA[2 * p:2 * p + 2] for p in range(256)]
    rows = b"".join(b"\x00" + b"".join(table[p] for p in data[r * w:(r + 1) * w]) for r in range(h))
    return (b"\x89PNG\r\n\x1a\n" + _chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 4, 0, 0, 0))
            + _chunk(b"IDAT", zlib.compress(rows, 6)) + _chunk(b"IEND", b""))


def carpeta(raiz, nombre):
    """The folder of map `nombre` under raiz, refusing names that leave it (the name arrives from the tablet)."""
    raiz = Path(raiz).resolve()
    d = (raiz / nombre).resolve()
    if d.parent != raiz or not nombre or nombre.startswith("."):
        raise ValueError(f"Nombre de mapa no válido: «{nombre}»")
    if not ((d / "map.yaml").is_file() and (d / "map.pgm").is_file()):
        raise ValueError(f"No hay ningún mapa llamado «{nombre}»")
    return d


def listar(raiz):
    raiz = Path(raiz)
    out = []
    if not raiz.is_dir():
        return out
    for d in sorted(raiz.iterdir(), key=lambda p: p.name):
        if d.name.startswith(".") or not (d / "map.yaml").is_file() or not (d / "map.pgm").is_file():
            continue
        try:
            meta = leer_yaml(d / "map.yaml")
            w, h, _ = leer_pgm((d / "map.pgm").read_bytes())
            caja = plano(d)[1]
        except (ValueError, IndexError, KeyError, OSError):
            continue          # a broken map is not offered; the folder stays for whoever looks at it
        out.append({"nombre": d.name, "fecha": time.strftime("%Y-%m-%d", time.localtime((d / "map.yaml").stat().st_mtime)),
                    "ancho": w, "alto": h, "resolucion": meta["resolucion"], "origen": meta["origen"], "encuadre": caja, "lugares": lugares.leer(d)})
    return out


def borrar(raiz, nombre):
    d = carpeta(raiz, nombre)
    nueva = d.with_name(f"{PREFIJO_BORRADO}{nombre}-{time.strftime('%Y%m%d-%H%M%S')}")
    d.rename(nueva)
    return nueva
