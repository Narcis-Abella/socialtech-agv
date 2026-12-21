"""The named places of a map, saved where the chair stood when someone pressed "Guardar aquí" on the tablet: <map dir>/places.yaml, one place per line,
`- {name: "Aula 3", x: 1.5, y: -2.25, yaw: 0.5}` (map frame, metres and radians). A place tapped on the plan has no yaw (`- {name: "Puerta", x: 1.5,
y: -2.25}`): the chair arrives facing the way it came. The name is written as a JSON string, which is also a valid YAML double-quoted
scalar, so the file reads with any YAML parser while this module needs none (the board's host python has no PyYAML). Writes are atomic (temp file + os.replace):
a power cut while saving leaves the old list, never half a file."""
import json
import os
import re
import tempfile
from pathlib import Path

FILE = "places.yaml"
MAX_LEN = 40
_LINE = re.compile(r'^- \{name: (".*"), x: (\S+), y: (\S+?)(?:, yaw: (\S+))?\}$')


def leer(carpeta_mapa):
    p = Path(carpeta_mapa) / FILE
    if not p.exists():
        return []
    out = []
    for line in p.read_text(encoding="utf-8").splitlines():
        m = _LINE.match(line.strip())
        if m:
            out.append({"nombre": json.loads(m.group(1)), "x": float(m.group(2)), "y": float(m.group(3)), "yaw": None if m.group(4) is None else float(m.group(4))})
    return out


def validar_nombre(nombre, existentes):
    """The cleaned name, or ValueError with the sentence the tablet shows."""
    n = (nombre or "").strip()
    if not n:
        raise ValueError("Pon un nombre al lugar")
    if len(n) > MAX_LEN:
        raise ValueError(f"El nombre es demasiado largo (máximo {MAX_LEN} caracteres)")
    if any(c in n for c in "\r\n\t"):
        raise ValueError("El nombre no puede tener saltos de línea")
    if n.casefold() in (e.casefold() for e in existentes):
        raise ValueError(f"Ya hay un lugar llamado «{n}»")
    return n


def _escribir(carpeta_mapa, lista):
    d = Path(carpeta_mapa)
    text = "".join(f'- {{name: {json.dumps(p["nombre"], ensure_ascii=False)}, x: {p["x"]!r}, y: {p["y"]!r}{"" if p["yaw"] is None else f", yaw: {p['yaw']!r}"}}}\n' for p in lista)
    fd, tmp = tempfile.mkstemp(dir=d, prefix=".places-", suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(text)
        os.replace(tmp, d / FILE)
    except BaseException:
        Path(tmp).unlink(missing_ok=True)
        raise
    return lista


def guardar(carpeta_mapa, nombre, x, y, yaw=None):
    lista = leer(carpeta_mapa)
    n = validar_nombre(nombre, [p["nombre"] for p in lista])
    return _escribir(carpeta_mapa, lista + [{"nombre": n, "x": float(x), "y": float(y), "yaw": None if yaw is None else float(yaw)}])


def borrar(carpeta_mapa, nombre):
    lista = leer(carpeta_mapa)
    resto = [p for p in lista if p["nombre"] != nombre]
    if len(resto) == len(lista):
        raise ValueError(f"No hay ningún lugar llamado «{nombre}»")
    return _escribir(carpeta_mapa, resto)
