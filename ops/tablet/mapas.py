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
_GA = bytes([0, 255]) * 90 + bytes([128, 50]) * (206 - 90) + bytes([255, 0]) * (256 - 206)


def pgm_a_png(pgm):
    w, h, data = leer_pgm(pgm)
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
        except (ValueError, IndexError, KeyError, OSError):
            continue          # a broken map is not offered; the folder stays for whoever looks at it
        out.append({"nombre": d.name, "fecha": time.strftime("%Y-%m-%d", time.localtime((d / "map.yaml").stat().st_mtime)),
                    "ancho": w, "alto": h, "resolucion": meta["resolucion"], "origen": meta["origen"], "lugares": lugares.leer(d)})
    return out


def borrar(raiz, nombre):
    d = carpeta(raiz, nombre)
    nueva = d.with_name(f"{PREFIJO_BORRADO}{nombre}-{time.strftime('%Y%m%d-%H%M%S')}")
    d.rename(nueva)
    return nueva
