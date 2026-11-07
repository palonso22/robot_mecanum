#!/usr/bin/env bash
# Corrida de práctica completa: simulador sin ventana + juez de práctica + software del equipo.
#
#   practica/correr_practica.sh [mapa] [segundos_de_corrida] [inmovil_s]
#
#   mapa                 mapa de práctica (default maze_1_6x5): maze_1_6x5, maze_2_6x5,
#                        maze_3_6x6, maze_4_metal_6x6, laberinto_simple, o un escenario
#                        propio de practica/mundos/ (pasillo_cajas: esquive de cajas)
#   segundos_de_corrida  default 600 (los 10 min del reglamento)
#   inmovil_s            default 60 (§11.3)
#
# Variables opcionales:
#   PASO_FISICA=0.002    simula más rápido (física menos fiel), vía jar_bringup/sim.launch.py
#                        (ese launch no acepta largada desplazada: SPAWN se ignora)
#   SPAWN="0.15 -0.1 0.2" largada desplazada: x y yaw (m, m, rad), como en la competencia
#   GUI=1                ventana de Gazebo + RViz con practica/practica.rviz (mapa, lo visto
#                        por la cámara, cajas detectadas, plan de Nav2, partículas, cámara)
#   GUI=rviz             sólo RViz (más liviano: la ventana de Gazebo baja el RTF)
#   NAV2=practica/x.yaml parámetros de Nav2 alternativos (sin recompilar)
#   RETARDO_MAPA=10      segundos simulados desde el primer /scan hasta que el juez publica
#                        /map (el template usa 40; Nav2 queda activo en ~3 s y la espera no
#                        cuenta para el puntaje, así que para desarrollar alcanza con 10)
#
# Es lo mismo que tools/correr_simulador.sh (que no se toca: es del template) pero
# con la duración, la inmovilidad y la largada configurables, y con TIEMPO DE
# SIMULACIÓN: el juez corre por practica/juez_sim.py, que cuenta con /clock, así que
# los 600 s son 600 s simulados aunque el RTF sea bajo (la corrida tarda más de
# pared, nada más). Ver ADR-0010.
#
# Requiere estar adentro del contenedor, con el workspace compilado
# (./container.sh build). Resultados en build/practica/<mapa>/.
set -o pipefail  # sin -u: el setup.bash de ROS usa variables sin definir

MAPA="${1:-maze_1_6x5}"
DURACION="${2:-600}"
INMOVIL="${3:-60}"

RAIZ="$(cd "$(dirname "$0")/.." && pwd)"
# En robot_mecanum el repo es el workspace de colcon (src/, install/ en la raíz).
WS="${WS:-$RAIZ}"
cd "$RAIZ"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash" ||
  { echo "no encuentro $WS/install: corré ./container.sh build"; exit 1; }
export ROS_DOMAIN_ID="${JAR_ROS_DOMAIN_ID:-78}" ROS_LOCALHOST_ONLY=1
export IGN_PARTITION="practica_$$" GZ_PARTITION="practica_$$"

SIM="$(ros2 pkg prefix --share yahboom_rosmaster_gazebo)"
MUNDO="$SIM/worlds/${MAPA}_victimas.world"
YAML="$SIM/maps/${MAPA}.yaml"
# Escenarios propios del equipo (practica/mundos/, p. ej. pasillo_cajas): mundo + mapa juntos.
if [[ -f "$RAIZ/practica/mundos/${MAPA}_victimas.world" ]]; then
  MUNDO="$RAIZ/practica/mundos/${MAPA}_victimas.world"
  YAML="$RAIZ/practica/mundos/${MAPA}.yaml"
fi
[[ -f "$MUNDO" && -f "$YAML" ]] || { echo "no existe el mapa de práctica '$MAPA'"; exit 1; }
N="$(python3 tools/mundos.py "$MUNDO")"
SALIDA="$RAIZ/build/practica/$MAPA${ETIQUETA:+_$ETIQUETA}"   # ETIQUETA=x: una carpeta por variante
rm -rf "$SALIDA"; mkdir -p "$SALIDA"
# Qué se corrió, para el registro de validación (validacion/README.md).
P_EQ="${PARAMS:-$(ros2 pkg prefix --share equipo_jar)/params/params.yaml}"
P_NAV="${NAV2:-$(ros2 pkg prefix --share equipo_jar)/params/nav2.yaml}"
{
  echo "version=${VERSION:-${ETIQUETA:-actual}}"
  echo "mapa=$MAPA"
  echo "params=$P_EQ"
  echo "params_md5=$(md5sum < "$P_EQ" | cut -c1-8)"
  echo "nav2=$P_NAV"
  echo "nav2_md5=$(md5sum < "$P_NAV" | cut -c1-8)"
  echo "odom_escala=${ODOM_ESCALA:-1.0}"
  echo "commit=$(git -C "$RAIZ" rev-parse --short HEAD 2>/dev/null)"
  echo "inicio=$(date '+%Y-%m-%d %H:%M')"
} > "$SALIDA/config.txt"

PIDS=()
limpiar() {
  for p in "${PIDS[@]:-}"; do [[ -n "$p" ]] && kill -INT -- "-$p" 2>/dev/null; done
  sleep 3
  for p in "${PIDS[@]:-}"; do [[ -n "$p" ]] && kill -KILL -- "-$p" 2>/dev/null; done
}
trap limpiar EXIT

read -r SX SY SYAW <<<"${SPAWN:-0 0 0}"
GUI="${GUI:-0}"
if [[ "$GUI" == "1" ]]; then VENTANA=(gui:=true headless:=false); else VENTANA=(gui:=false headless:=true); fi
if [[ "$GUI" != "0" && -z "${DISPLAY:-}" ]]; then
  echo "GUI=$GUI pero no hay DISPLAY: entrá al contenedor desde la sesión gráfica (./container.sh enter)"
  exit 1
fi
echo "[1/5] Simulador: $MAPA, $N víctimas, largada ($SX, $SY, $SYAW)"
if [[ -n "${PASO_FISICA:-}" ]]; then
  setsid ros2 launch jar_bringup sim.launch.py world:="$MUNDO" "${VENTANA[@]}" rviz:=false \
    physics_step:="$PASO_FISICA" \
    > "$SALIDA/simulador.log" 2>&1 &
else
  setsid ros2 launch yahboom_rosmaster_gazebo rosmaster_gazebo_fortress.launch.py world:="$MUNDO" \
    "${VENTANA[@]}" rviz:=false spawn_x:="$SX" spawn_y:="$SY" spawn_yaw:="$SYAW" \
    > "$SALIDA/simulador.log" 2>&1 &
fi
PIDS+=("$!")

RETARDO_MAPA="${RETARDO_MAPA:-10}"
echo "[2/5] Juez de práctica en tiempo de simulación (publica /map $RETARDO_MAPA s simulados después del primer /scan)"
setsid python3 practica/juez_sim.py --mundo "$MUNDO" --mapa "$YAML" --esperar-topic /scan \
  --retardo "$RETARDO_MAPA" \
  --duracion "$DURACION" --inmovil "$INMOVIL" --ground-truth \
  --salida "$SALIDA/resultado.json" --registro "$SALIDA/eventos.jsonl" > "$SALIDA/juez.log" 2>&1 &
JUEZ=$!; PIDS+=("$JUEZ")
setsid python3 tools/grabar_trayectoria.py --salida "$SALIDA/trayectoria.jsonl" \
  > /dev/null 2>&1 &
PIDS+=("$!")

# grep sin -q: con pipefail, -q corta la tubería y ros2 muere por SIGPIPE aunque el topic esté.
hay_joint_states() { ros2 topic list 2>/dev/null | grep -x /joint_states > /dev/null; }
for _ in $(seq 1 120); do hay_joint_states && break; sleep 2; done
hay_joint_states ||
  { echo "el simulador no publica /joint_states: ¿faltan dependencias? (./container.sh deps)"
    grep -E "Err\]|process has died" "$SALIDA/simulador.log" | head; exit 1; }

# (Desde el mail del 31/10 el robot real ya no tiene este sesgo, encoder_cpr 1040 → 1320; queda para
# reproducir el bag de la semana 10.)
# ODOM_ESCALA=1.22: la odometría de ruedas se pasa ese factor en avance y giro, como el robot real
# (bag de la semana 10: el LiDAR y la IMU dan 0,77-0,84 de lo que dice /odom). Reemplaza el nodo de
# odometría del simulador por uno igual con el radio de rueda escalado, antes de que salga /map.
if [[ -n "${ODOM_ESCALA:-}" ]]; then
  pkill -f "^python3 $SIM/scripts/wheel_state_odometry.py$"
  sleep 1
  RADIO="$(python3 -c "print(0.0325 * $ODOM_ESCALA)")"
  echo "     odometría con escala $ODOM_ESCALA (wheel_radius $RADIO)"
  setsid python3 "$SIM/scripts/wheel_state_odometry.py" --ros-args -p wheel_radius:="$RADIO" \
    > "$SALIDA/odometria.log" 2>&1 &
  PIDS+=("$!")
fi

echo "[3/5] RTF del simulador (10 s de pared)"
DURACION="$DURACION" SALIDA="$SALIDA" python3 - <<'PY'
import os, time, rclpy
from rosgraph_msgs.msg import Clock
rclpy.init(); n = rclpy.create_node('medidor_rtf'); m = []
n.create_subscription(Clock, '/clock', lambda c: m.append((time.monotonic(), c.clock.sec + c.clock.nanosec * 1e-9)), 10)
t0 = time.monotonic()
while time.monotonic() - t0 < 10:
    rclpy.spin_once(n, timeout_sec=0.1)
rtf = (m[-1][1] - m[0][1]) / (m[-1][0] - m[0][0]) if len(m) > 2 else 0.0
duracion = float(os.environ['DURACION'])
aviso = f'   <- bajo: la corrida va a tardar ~{duracion / rtf / 60:.0f} min de pared' if 0 < rtf < 0.8 else ''
print(f'     RTF = {rtf:.2f}{aviso}')
with open(os.path.join(os.environ['SALIDA'], 'config.txt'), 'a') as f:
    f.write(f'rtf={rtf:.2f}\n')
PY

if [[ "$GUI" != "0" ]]; then
  echo "     RViz: practica/practica.rviz"
  setsid rviz2 -d "$RAIZ/practica/practica.rviz" --ros-args -p use_sim_time:=true \
    > "$SALIDA/rviz.log" 2>&1 &
  PIDS+=("$!")
fi

setsid python3 "$RAIZ/practica/diagnostico.py" --salida "$SALIDA/diagnostico.csv" \
  > "$SALIDA/diagnostico.log" 2>&1 &
DIAG=$!; PIDS+=("$DIAG")

echo "[4/5] Software del equipo (victimas:=$N)"
# NAV2=ruta.yaml prueba otros parámetros de Nav2 sin recompilar (p. ej. otro controlador).
EXTRA_NAV2=()
[[ -n "${NAV2:-}" ]] && EXTRA_NAV2=(params_nav2:="$(realpath "$NAV2")")
[[ -n "${PARAMS:-}" ]] && EXTRA_NAV2+=(params:="$(realpath "$PARAMS")")
setsid ros2 launch equipo_jar competencia.launch.py use_sim_time:=true victimas:="$N" "${EXTRA_NAV2[@]}" \
  > "$SALIDA/equipo.log" 2>&1 &
PIDS+=("$!")
echo "     siguiendo la misión (log completo en $SALIDA/equipo.log)..."
tail -n +1 -F "$SALIDA/equipo.log" 2>/dev/null |
  grep --line-buffered -E "\[mision\]: (estado|REPORTE|/done)|CONFIRMADO|Traceback|process has died" &
TAIL=$!

wait "$JUEZ"
kill "$TAIL" 2>/dev/null
kill -INT -- "-$DIAG" 2>/dev/null

echo "[5/5] Resultado"
python3 tools/graficar_corrida.py --mapa "$YAML" --resultado "$SALIDA/resultado.json" \
  --trayectoria "$SALIDA/trayectoria.jsonl" --salida "$SALIDA/grafico.png" > /dev/null 2>&1
python3 tools/resumen_corrida.py --resultado "$SALIDA/resultado.json" --salida "$SALIDA/resumen.md" &&
  cat "$SALIDA/resumen.md"
echo "Gráfico: $SALIDA/grafico.png"
echo
echo "=== Diagnóstico de movimiento ==="
python3 "$RAIZ/practica/diagnostico.py" --resumir "$SALIDA/diagnostico.csv" --log "$SALIDA/equipo.log"
