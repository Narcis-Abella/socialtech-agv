# ops/tablet: the tablet server

The iPad on the chair opens a web page served by the board itself (over the robot's Wi-Fi: no app to install). `tablet_host.py` serves that page, talks to it
over one WebSocket, starts and stops the board's modes with the `ops/` scripts, and drives the chair through `tablet_bridge`
(`src/interface/socialtech_tablet`), a ROS 2 node inside the robot container. It runs on the host, outside docker, because it is what starts the containers.

```
python3 ops/tablet/tablet_host.py --simulado            # a laptop: fake chair and a demo floor, http://localhost:8080
python3 ops/tablet/tablet_host.py --simulado --demo ~/maps/MAP      # the same on a real map: recording plays its mapping run back
~/venv-ops/bin/python3 ops/tablet/tablet_host.py        # the board (normally the systemd unit host/socialtech-tablet.service)
```

`--simulado` needs no board, ROS or docker (`simulado.py`), only `websockets` and numpy. On the board it needs `websockets==15.0.1` in `~/venv-ops`
(`host/setup_host.sh` installs it with `TABLET=1` in `robot.conf`; numpy comes from the system, as for `bag_check`). The PIN for mapping and deleting maps is `TABLET_PIN` (default 1234).

On the iPad set Auto-Lock to Never (Settings, Display & Brightness). A locked iPad stops its heartbeat and that stops the chair; the page asks to keep the
screen on, but browsers only grant it to https pages or localhost, and the board serves plain http.

| File | What |
|---|---|
| `tablet_host.py` | HTTP (the page in `web/`, also at `/llamar`; each map's plan as `/mapas/<map>.png`) and the WebSocket `/ws`; at start, navigation on the last map used (`~/maps/.ultimo`) |
| `tablet_core.py` | The decisions: which order is allowed now, what goes to the bridge, the heartbeat watchdog (1.5 s without one during a trip = stop), the state |
| `modos.py` | The four modes: idle, recording (`record_bag.sh`), processing (`make_map.sh`), navigating (`PROD=1 NAV=1 BASE=1 TABLET=1 nav_live.sh`); one at a time, on a pseudo-terminal, stopped with Ctrl-C |
| `enlace.py` | TCP link to `tablet_bridge` on 127.0.0.1:8765, one JSON object per line |
| `mapas.py`, `lugares.py` | `~/maps/<map>/` as the tablet sees it, and its named places (`places.yaml`). The plan is drawn like a plan: without stray specks (the live view's rule: wall groups under 5 m), the scan's dots joined into solid walls (gaps under 10 cm), the floor tinted and the unknown left out, framed to the building; Nav2 and `rutas.py` still read `map.pgm` as it is |
| `simulado.py` | The fake chair and the demo floor of `--simulado` |
| `repeticion.py` | `--demo`: the trajectory of a real mapping run and the scans of the live view cast over its plan |
| `rutas.py` | Routes on a map's plan (A* at 10 cm, walls grown by half the chair's width, 0.29 m, as Nav2's footprint: it goes through doors forwards): the fake chair's trips, and how far the chair is from whoever calls it |
| `vista.py` | What is kept of the live view while recording: every cell seen and the path, for tablets that connect late |
| `web/` | The tablet's page |

## Calling the chair from another device

Any device on the board's Wi-Fi (a phone) can open `http://socialtech-nano.local:8080/llamar`: the active map's plan with the chair moving, what it is
doing and a button. Tap where you are and «Llamar a la silla aquí» sends it there (to the nearest point it fits, 0.5 m at most), if it is free. No PIN.

The server keeps the chair's shared state, `silla` in the state: `buscando` (a call under way), `transportando` (a trip asked from the chair's tablet),
`ocupada` (arrived, until someone presses «Dejar la silla libre» on the chair's tablet, or «Ya no la necesito» on the device that called), `no_disponible`
with its reason, or `libre`. A trip asked from the chair's tablet takes the chair at once (someone is sitting on it); `ocupada` is kept in `~/maps/.silla`
across restarts. The times: the route on the plan (`rutas.py`, not Nav2's: it knows the walls, not the people) over the chair's average speed measured
under way (0.4 m/s until 10 s are measured), plus what is left of a transport under way. The call page beats the heartbeat only during its own call, when
it shows PARAR: a phone left open in a pocket does not keep the chair going.

## Protocol

Tablet to server, `{"orden": …, "id": optional, …}`: `ir_a {lugar}`, `pausar`, `seguir`, `cancelar`, `parar`, `soltar_parada`, `latido` (every 0.5 s),
`empezar_mapeado {nombre, pin}`, `terminar_mapeado`, `descartar_mapeado`, `guardar_lugar {nombre}` (the chair's pose now) or `guardar_lugar {nombre, x, y}` (a point tapped on the plan, moved to where the chair fits, with no yaw: a trip there arrives facing the way it came), `borrar_lugar {nombre}`,
`usar_mapa {mapa}`, `borrar_mapa {mapa, pin}`, the call page's `estimar {x, y}` (the answer adds `segundos` or the `motivo` there is none),
`llamar {x, y, aparato}` and `cancelar_llamada {aparato}` (`aparato`: the device's own id), the chair tablet's `dejar_libre`, and with `--simulado` only
`sim {que: obstaculo | perdida | bateria | sin_vista | fallo}`, and `sim {que: llevar, x, y}` (the fake chair has no remote: the places screen sets it where it was tapped).

Server to tablet: `{"tipo": "respuesta", "id", "ok", "error"}` for each order with an id (the error is the sentence the tablet shows), `{"tipo": "mapas",
"mapas": [{nombre, fecha, ancho, alto, resolucion, origen, lugares}]}` on connect and when maps or places change, and `{"tipo": "estado", modo, mapa, ros,
ubicacion (ok | ubicandose | perdida | desconocida), motivo, pose, viaje, bateria, parada, grabacion, procesado, error, silla}` twice a second and on every
change; `viaje` has `tipo` (llamada | transporte) and `origen` (the saved place it started near), `silla` is `{estado, motivo, de, a, aparato, queda_s}`.

Server to bridge: `{"orden": "ir_a", x, y, yaw}`, `cancelar`, `parar`, `soltar_parada`, `latido` (every 0.5 s). Bridge to server, about five times a second:
`{ubicacion, motivo, pose, viaje, bateria, parada}`.

The live view while recording: `record_bag.sh` runs with `VISTA=1`, and `vista_mapeo` (`socialtech_tablet`, next to FAST-LIO2) speaks on the bridge's port,
one line per scan: `{"tipo": "vista", t, pose: {x, y, yaw} | null, pared: [[x_cm, y_cm], …], suelo: [[x_cm, y_cm], …]}`, the 5 cm cells (lower-left corner)
of the scan's walls (0.10-1.80 m, the band of the 2D map) and floor, in FAST-LIO2's world levelled with the still phase's IMU. The server passes each one on
at once with `senal` (scans in the last second) and `giro`, and sends `{"tipo": "vista_todo", pared, suelo, camino, giro}` (everything seen, a path point
every 20 cm) to a tablet that connects mid-recording. `giro` (degrees, counterclockwise) turns the drawing so the walls are straight and the plan
landscape, as `make_map.sh` will turn the map (`vista.giro`, every 3 s in a thread, from every wall cell; a turn only 2 % straighter than the one in use
does not move the view, and it keeps its quarter turn while the plan is about as tall as wide). The tablet leaves stray cells out (reflections, things seen through a window): it draws a cell once its group, cells under 10 cm
apart, has 100 (5 m of wall). A new recording starts empty. It is a preview: the map is `make_map.sh`'s, afterwards. `--simulado --demo` makes the
same messages from a real run's trajectory, with rays cast over its plan.

## Tests

`pytest ops/tablet` (no ROS, no board; `test_tablet_host.py` is skipped without `websockets`).
