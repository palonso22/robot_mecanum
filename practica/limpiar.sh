#!/usr/bin/env bash
# Mata todo lo que puede quedar de una práctica anterior: el script, el simulador, el juez,
# el software del equipo, Nav2, RViz y el daemon de ros2. Dos corridas vivas en el mismo
# dominio se pisan (dos supervisores publicando /cmd_vel, dos jueces) y el robot no arranca.
#
#   bash practica/limpiar.sh
patron='correr_practica\.sh|ros2 launch|juez_sim\.py|grabar_trayectoria\.py|diagnostico\.py'
patron+='|ign gazebo|gz sim|rviz2|/opt/ros/humble/lib/|/rosmaster_ws/install/|/robot_mecanum/install/'
patron+='|ros2-daemon'
patron+='|tail -n \+1 -F .*/build/practica/'
pkill -INT -f "$patron" 2>/dev/null
sleep 3
pkill -KILL -f "$patron" 2>/dev/null
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
# Los zombis (estado Z) ya terminaron: el contenedor no tiene init que los recoja.
vivos="$(ps -eo pid=,stat=,args= | awk '$2 !~ /^Z/' | grep -E -- "$patron" | grep -v grep)"
if [[ -n "$vivos" ]]; then
  echo "siguen vivos:"; echo "$vivos"; exit 1
fi
echo "limpio"
