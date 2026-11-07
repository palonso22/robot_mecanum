#!/usr/bin/env bash
# Reproduce un bag del robot real contra nuestra localización y percepción, y las puntúa.
#
#   practica/probar_bag.sh [bag] [mapa.yaml] [cajas.yaml]
#
# Por defecto, el bag de la semana 10 (arena con cajas, robot real) con su mapa vacío y los
# centros reales de las cajas. Levanta map_server + AMCL (con params/nav2.yaml) + percepción
# (con params/params.yaml) + practica/juez_bag.py, reproduce el bag con --clock y, al terminar,
# deja en build/bag/<etiqueta>/ resumen.md, serie.csv, mapa.png y los logs.
#
# Variables opcionales:
#   ETIQUETA=x           subcarpeta de resultados (default: nombre del bag)
#   NAV2=practica/x.yaml parámetros extra para AMCL (se aplican encima de nav2.yaml)
#   PARAMS=practica/x.yaml parámetros extra para percepción (encima de params.yaml)
#   VELOCIDAD=1.0        velocidad de reproducción del bag
#   GUI=rviz             abre RViz con practica/practica.rviz
#   LOCALIZACION=fija    map→odom fijo en cero en vez de AMCL: cree en la odometría (sirve de
#                        referencia: al principio del bag el robot está quieto en la largada)
#
# Usa su propio dominio de ROS (ROS_DOMAIN_ID=57 por defecto): se puede correr con una
# práctica andando. Requiere estar adentro del contenedor, con el workspace compilado.
set -o pipefail

RAIZ="$(cd "$(dirname "$0")/.." && pwd)"
# En robot_mecanum el repo es el workspace de colcon (src/, install/ en la raíz).
WS="${WS:-$RAIZ}"
SEMANA10="$WS/src/jar_workshops/semana-10-sim-a-real"
# El bag de la semana 10 conserva la escala de odometría vieja (~1,27 de más). Para el robot ya
# corregido (mail del 31/10) pasar el bag y el mapa nuevos como argumentos 1 y 2.
BAG="${1:-$WS/bags/laberinto_victimas}"
MAPA="${2:-$SEMANA10/mapa_laberinto/mapas/laberinto_vacio.yaml}"
CAJAS="${3:-$SEMANA10/evaluador_victimas/config/cajas.yaml}"
ETIQUETA="${ETIQUETA:-$(basename "$BAG")}"
SALIDA="$RAIZ/build/bag/$ETIQUETA"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID_BAG:-57}"

if [[ ! -d "$BAG" ]]; then
  echo "no está el bag $BAG: bajalo de la release semana-10-datos de jar_workshops" >&2
  exit 1
fi
cd "$RAIZ"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
mkdir -p "$SALIDA"
rm -f "$SALIDA"/*.log

extra_nav2=(); [[ -n "$NAV2" ]] && extra_nav2=(--params-file "$RAIZ/$NAV2")
extra_params=(); [[ -n "$PARAMS" ]] && extra_params=(--params-file "$RAIZ/$PARAMS")
SIM=(-p use_sim_time:=true)
pids=()

ros2 run nav2_map_server map_server --ros-args -p yaml_filename:="$MAPA" "${SIM[@]}" \
  > "$SALIDA/map_server.log" 2>&1 & pids+=($!)
if [[ "$LOCALIZACION" == fija ]]; then
  ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom \
    --ros-args "${SIM[@]}" > "$SALIDA/amcl.log" 2>&1 & pids+=($!)
  manejados="['map_server']"
else
  ros2 run nav2_amcl amcl --ros-args --params-file src/equipo_jar/params/nav2.yaml \
    "${extra_nav2[@]}" "${SIM[@]}" > "$SALIDA/amcl.log" 2>&1 & pids+=($!)
  manejados="['map_server','amcl']"
fi
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_bag \
  -p autostart:=true -p "node_names:=$manejados" "${SIM[@]}" \
  > "$SALIDA/lifecycle.log" 2>&1 & pids+=($!)
ros2 run jar_percepcion percepcion --ros-args --params-file src/equipo_jar/params/params.yaml \
  "${extra_params[@]}" "${SIM[@]}" > "$SALIDA/percepcion.log" 2>&1 & pids+=($!)
python3 practica/juez_bag.py --ros-args -p cajas:="$CAJAS" -p salida:="$SALIDA" "${SIM[@]}" \
  > "$SALIDA/juez.log" 2>&1 &
juez=$!
if [[ "$GUI" == rviz ]]; then
  rviz2 -d practica/practica.rviz --ros-args "${SIM[@]}" > /dev/null 2>&1 & pids+=($!)
fi

# AMCL y el mapa tienen que estar activos antes de que arranque el bag (la pose inicial se
# toma al activarse, y /tf_static sale una sola vez al principio del bag).
for _ in $(seq 60); do
  grep -q "Managed nodes are active" "$SALIDA/lifecycle.log" && break
  sleep 0.5
done
sleep 2
echo "reproduciendo $(basename "$BAG") (dominio $ROS_DOMAIN_ID) → $SALIDA"
ros2 bag play "$BAG" --clock -r "${VELOCIDAD:-1.0}" > "$SALIDA/bag.log" 2>&1
sleep 2

kill -INT "$juez"
wait "$juez"
kill -INT "${pids[@]}" 2>/dev/null
sleep 2
kill -KILL "${pids[@]}" 2>/dev/null
wait 2>/dev/null
echo "resultados en $SALIDA/"
