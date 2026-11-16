# Code structure and responsibilities

What each package, node, class and module of the JAR challenge software is responsible
for, and how they talk to each other. Read this before changing the code; read the module
docstrings for the details of each algorithm.

Scope: the four team packages on the `jar_challenge` branch (`equipo_jar`,
`jar_exploracion`, `jar_percepcion`, `jar_supervisor`), as of `jar_challenge` commit
`c96e6c1`. The simulator packages (`yahboom_rosmaster_*`, `jar_bringup`) are not covered.

Identifiers (classes, states, topics, parameters) are in Spanish, as in the code. The
reasons behind each design are in the team's decision records (ADR-0002 to ADR-0011), which
live in `challenge_jar_2026/docs/torneo/adr/`; module docstrings cite them by number.

## The pattern every package follows

Each package splits into two layers:

| Layer | What it is | Example |
|---|---|---|
| **Node** (`*.py` with a `Nodo*` class) | Thin ROS wrapper: subscribes, converts messages to plain Python/numpy, calls the logic, publishes the result. No decisions. | `mision.py` → `NodoMision` |
| **Logic** (modules that say "sin ROS" in their docstring) | The algorithm, with no ROS imports. Takes plain values, returns plain values. | `maquina_mision.py` → `Mision` |

Consequences you rely on when changing code:

- The logic is unit-tested without a simulator: `pytest src/*/test` (221 tests). A change to
  behaviour belongs in a logic module and gets a test there.
- Tunables are `Config*` dataclasses in the logic modules. The nodes fill them from
  `src/equipo_jar/params/params.yaml` (Nav2's in `params/nav2.yaml`). Practice variants live
  in `practica/ajuste/cfg_*.yaml` and are passed with `PARAMS=` / `NAV2=`.
- The mission is a pure step function: `Mision.paso(Entradas) -> Acciones`. The node gathers
  everything it knows into `Entradas`, and executes whatever comes back in `Acciones`.

## How the nodes talk

```
/map ─► amcl (Nav2) ─► TF map→odom
/scan, /cam_1/color/* ─► percepcion ─► /jar/candidatos ─► explorador, mision
                                   └─► /jar/objetivos ──► mision ─► /victimas, /done
explorador ─► /jar/exploracion (next goal) ─► mision ─► navigate_to_pose (Nav2) ─► /jar/cmd_vel_nav ─┐
mision ─► /jar/cmd_vel_mision (turns, narrow passages, escapes) ──────────────────────────────────────┴► supervisor ─► /cmd_vel
mision ─► /jar/exploracion/visitado, /jar/exploracion/descartar ─► explorador
mision ─► /jar/bloqueos ─► global costmap (bloqueos_layer)
```

Two single-owner rules hold the system together:

- **Only `supervisor` publishes `/cmd_vel`.** Everyone else asks on `/jar/cmd_vel_*`.
- **Only `mision` publishes `/victimas` and `/done`.** Perception and exploration only
  suggest.

Everything is in the `map` frame unless a docstring says "marco del robot" (robot frame:
x forward, y left).

## `equipo_jar`: the mission

Runs the whole run from start to `/done`: decides where to go, handles stuck situations and
narrow gaps, and is the only one that reports victims. `launch/competencia.launch.py`, the
single launch file that starts everything, also lives here.

### Node: `NodoMision` (`mision.py`)

| Subscribes | Publishes |
|---|---|
| `/map`, `/global_costmap/costmap`, `/plan`, `/odom`, `/scan` | `/victimas`, `/done` |
| `/jar/objetivos`, `/jar/candidatos`, `/jar/exploracion` | `/jar/cmd_vel_mision` |
| `/jar/supervisor/estado` | `/jar/exploracion/visitado`, `/jar/exploracion/descartar` |
| Action client: `navigate_to_pose` | `/jar/bloqueos` (blocked gaps, for the costmap) |
| | `/jar/mision/estado`, `/jar/mision/goal`, `/jar/huecos` (debug/RViz) |

Its periodic `ciclo` builds `Entradas`, calls `Mision.paso`, and executes `Acciones`: send
or cancel the Nav2 goal, publish the velocity request, publish reports, tell the explorer
what was visited or discarded, block gaps in the costmap. It also measures LiDAR gaps
(`medir_huecos_en`) and keeps the gap registry.

### Classes and modules

| Class / function | File | Responsibility |
|---|---|---|
| `Mision` | `maquina_mision.py` | Mission state machine. One `paso()` per cycle. Owns the current goal, the time budget, and every maneuver below. |
| `Estado` | `maquina_mision.py` | `ESPERANDO_MAPA → LOCALIZANDO → EXPLORANDO ⇄ ORIENTANDO → REGRESANDO → AJUSTANDO → TERMINADO` |
| `Entradas` | `maquina_mision.py` | Everything the mission sees in one cycle: time, poses, Nav2 result, the explorer's goal, candidates, confirmed targets, LiDAR points, gaps, stuck timers. |
| `Acciones` | `maquina_mision.py` | Everything it wants done: velocity `cmd`, `goal`, `cancelar`, `descartar`, `visitado`, `bloquear`, `reportes`, `done`. |
| `Config` | `maquina_mision.py` | Mission tunables (timeouts, stuck thresholds, which maneuvers are enabled). |
| `PoliticaReportes` | `politica_reportes.py` | Decides which confirmed targets become reports: never two within `radio_union` of each other, never more than the N slots (`victimas:=N`). At the end (`sobrantes`), spends leftover slots on unconfirmed candidates. |
| `armar_reporte` | `reportes.py` | Builds the official `PointStamped` report and rejects invalid values. Every report goes through it. |
| `RegistroHuecos`, `Hueco`, `HuecoMapa` | `huecos.py` | Measures gaps between obstacles in each scan and merges repeated measurements of the same gap in `map`, keeping the narrowest. Used to decide whether a gap Nav2 refuses is actually passable. |
| `huecos_del_scan`, `cuello_en_camino` | `huecos.py` | Gap detection in one scan; narrowest point of a path on the static map. |
| `comando`, `tapon`, `ancho_en_plan`, … | `paso_angosto.py` | Narrow-passage maneuver: drives the robot through a gap Nav2 won't plan through, centring on the LiDAR, and builds the "plug" that blocks a gap that can't be crossed. |

What happens in `EXPLORANDO`, in priority order, each cycle (`Mision._explorando`):

1. Go home if all slots are reported or the time left only covers the trip back.
2. Let a running maneuver finish: `_vigilar` (immobility safety net), `_escapando`
   (backing away from an obstacle), `_pasando` (narrow passage), `_midiendo` (going to
   measure a bottleneck).
3. Go home if the explorer says coverage is finished.
4. With a goal: handle "stuck right next to it" (count it as reached), "stuck before a gap"
   (cross it or block it), success (switch to `ORIENTANDO` to look around), or failure (go
   measure, or discard the goal and tell the explorer).
5. Without a goal: take the explorer's next one.

## `jar_exploracion`: where to look next

Keeps track of which floor the camera has already seen, and proposes the next goal: either
an inspection pose for a candidate, or the pose that sees the most unseen floor per metre
travelled.

### Node: `NodoExplorador` (`explorador.py`)

| Subscribes | Publishes |
|---|---|
| `/map` (first message only, see the note below), `/global_costmap/costmap` | `/jar/exploracion` (JSON: goal, whether it's an inspection, coverage, finished) |
| `/odom`, `/cam_1/color/camera_info` (field of view) | `/jar/exploracion/visto` (seen grid, for RViz) |
| `/jar/candidatos`, `/jar/exploracion/visitado`, `/jar/exploracion/descartar` | |

Two timers: `marcar` (marks the camera cone as seen, 5 Hz) and `proponer` (picks the next
goal, 1 Hz).

### Classes and modules

| Class / function | File | Responsibility |
|---|---|---|
| `Grilla` | `cobertura.py` | Coarse grid (0.10 m) over the map. Holds what's been seen (`visto`), what's blocked (map walls + lethal costmap cells), and answers all geometric questions: ray casting of the camera cone (`marcar_visto`), reachable area (`zona_libre`), path distances (`distancia_por_camino`, Dijkstra), best inspection pose (`mejor_inspeccion`), best coverage goal (`mejor_goal`). |
| `Grilla.actualizar_costmap` | `cobertura.py` | Merges what Nav2 sees but the map doesn't (boxes): they block the camera's view and paths. Ignores lethal cells near a known wall (the same wall, offset by localization error). |
| `Inspecciones` | `inspecciones.py` | How many times each candidate has been sent for inspection, which ones are undecided, and when to give them one more try. |
| `zonas.ordenar`, `zonas.zonas_sin_ver` | `zonas.py` | Optional zone planning (`planificar_zonas`): orders the unseen zones to minimise the expected time to find the remaining victims. |

## `jar_percepcion`: finding red boxes

Finds objects the LiDAR sees but the map doesn't, decides whether each one is a victim
(red) or a distractor by looking at it with the camera, and publishes confirmed victims with
a stable position in `map`.

### Node: `NodoPercepcion` (`percepcion.py`)

| Subscribes | Publishes |
|---|---|
| `/map`, `/odom`, `/scan` | `/jar/candidatos` (JSON list with state per candidate) |
| `/cam_1/color/image_raw`, `/cam_1/color/camera_info` | `/jar/objetivos` (JSON list of red targets, with `confirmado`) |
| | `/jar/candidatos/marcadores`, `/jar/objetivos/marcadores` (RViz) |

Per image (`al_imagen`), throttled and skipped while turning fast: segment red, match each
red blob to LiDAR points in the same direction, check the blob's height is that of a box at
that distance, reject points on map walls, estimate the box centre, feed the tracker; then
`inspeccionar` updates candidates from the scan and votes on those the camera sees head-on.

### Classes and modules

| Class / function | File | Responsibility |
|---|---|---|
| `Candidatos`, `Candidato` | `candidatos.py` | Lifecycle of every object found by the LiDAR: `posible → sin_inspeccionar → victima` or `descartado`. Merges repeated sightings, counts red / not-red votes, drops objects that disappear. |
| `objetos_del_scan`, `agrupar_scan` | `candidatos.py` | Splits a scan into point groups and keeps the box-sized ones that are not map walls. **Depends on a map that does not contain the boxes.** |
| `en_vista`, `vista_concluyente`, `confirmar_con_candidatos` | `candidatos.py` | When a camera view counts as a vote, and when a red track is accepted as a victim (it must lie on a LiDAR candidate). |
| `segmentar_rojo`, `Blob` | `color.py` | Red segmentation of the RGB image (HSV thresholds in `ConfigColor`), blobs sorted by size. |
| `ventana_angular`, `puntos_en_ventana`, `alto_coherente`, `estimar_centro` | `fusion.py` | Camera ↔ LiDAR geometry: image column → bearing in the laser frame, the LiDAR points behind a blob, the size check, and the box centre (visible face pushed back by half a box). |
| `Tracker`, `Objetivo` | `tracker.py` | Red detections in `map`, merged within `radio_union_m` (0.35 m). A target is confirmed after `observaciones_min` (5) detections seen from different places. Its averaged position is what gets reported. |

## `jar_supervisor`: the only way to the wheels

The single publisher of `/cmd_vel`. Picks one request, limits it, brakes before obstacles,
and holds the robot still before `/map` and after `/done`.

### Node: `NodoSupervisor` (`supervisor.py`)

| Subscribes | Publishes |
|---|---|
| `/jar/cmd_vel_mision`, `/jar/cmd_vel_nav` (requests) | `/cmd_vel` |
| `/scan`, `/odom`, `/imu/data` | `/jar/supervisor/estado`, `/jar/supervisor/marcadores` |
| `/map` (activates), `/done` (stops for good) | |

Runs its own loop thread (`bucle`) at a fixed rate.

### Classes and modules

| Class / function | File | Responsibility |
|---|---|---|
| `Supervisor` | `logica.py` | Per cycle (`comando`): pick the highest-priority fresh request (`mision` over `nav`; a request older than `vencimiento_s`, 0.5 s in `params.yaml`, is ignored), clamp speed and acceleration (`_limitar`, `_suavizar`), brake if the robot's rectangle would hit LiDAR points (`_frenar`), and cancel rotation if the wheels turn but the IMU says the robot doesn't (`_patinando`). |
| `Estado` | `logica.py` | `ESPERANDO_MAPA → ACTIVO → DETENIDO`. Outputs zero outside `ACTIVO`. |
| `hueco_en_direccion`, `direccion_mas_libre`, `giro_para_salir`, `giro_libre`, `scan_a_puntos` | `logica.py` | Free-space geometry around the robot's rectangle. Also used by the mission for escapes and narrow passages. |

## Nav2 (configured, not written)

Started by `competencia.launch.py` without `map_server` (the judge publishes `/map`), with
its velocity output remapped to `/jar/cmd_vel_nav`. Parameters in
`src/equipo_jar/params/nav2.yaml`.

| Node | Role here |
|---|---|
| `amcl` | Localizes against `/map` (omni motion model) and publishes `map → odom`. |
| `planner_server`, `controller_server` | Plan and follow the path to the mission's goal. |
| `behavior_server`, `bt_navigator` | Recovery behaviours and the `navigate_to_pose` action the mission calls. |
| global costmap `bloqueos_layer` | Marks the gaps the mission blocked (`/jar/bloqueos`) as obstacles. |

## Where to change what

| You want to… | Change |
|---|---|
| Tune thresholds, speeds, gains | `params/params.yaml` (or a `practica/ajuste/cfg_*.yaml` variant) |
| Change Nav2 behaviour (planner, controller, costmaps, AMCL) | `params/nav2.yaml` |
| Change the run's flow (when to return, how to react when stuck) | `Mision` in `maquina_mision.py` |
| Change when / how many reports are sent | `PoliticaReportes` in `politica_reportes.py` |
| Change where the robot goes to look | `Grilla.mejor_goal` / `mejor_inspeccion` in `cobertura.py` |
| Change how a box is detected or classified | `candidatos.py` (LiDAR), `color.py` (red), `fusion.py` (geometry), `tracker.py` (confirmation) |
| Change speed limits, braking or source priority | `Supervisor` in `logica.py` (`FUENTES` in `supervisor.py`) |
| Add a node | Add it to `launch/competencia.launch.py` with `parameters=[params, tiempo, …]` |

## Assumptions to know before changing localization (e.g. SLAM)

The code assumes a fixed, complete map that arrives once and does not contain the boxes:

- `NodoExplorador.al_mapa` builds `Grilla` from the **first** `/map` and ignores later ones;
  the grid's size and origin are fixed.
- `objetos_del_scan` and `Grilla.actualizar_costmap` treat "seen by the LiDAR but not on the
  map" as "an object". A map built online would contain the boxes as walls.
- Every node starts acting on the first `/map` message (it is the start signal from the
  judge).

`mision`, `percepcion` and `supervisor` already recompute on every `/map` message.
