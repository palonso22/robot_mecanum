# Inicio rápido

Todo ROS corre **adentro del contenedor**. Los archivos se editan desde el host.
Nunca uses `colcon build` en el host.

## 1. Todo de una: script con una pestaña por proceso

Desde una terminal **del escritorio** (no SSH):

```bash
~/challenge_jar_2026/yahboom_rosmaster/src/jar_bringup/scripts/iniciar.sh
```

Abre una ventana con las pestañas `bash`, `Sim` y `Teleop`, todas adentro del
contenedor, y deja un shell abierto en cada una al cortar con Ctrl+C.

| opción | qué hace |
|---|---|
| `-b` | compila todo el workspace antes de abrir las pestañas |
| `-w maze_1_6x5_victimas` | elige el mundo (por defecto `laberinto_simple_victimas`) |
| `-s semana04` | agrega la pestaña `Semana04`: compila `deteccion_color` y corre `detector` |

Ejemplos:

```bash
iniciar.sh -b                      # primera vez o después de agregar paquetes
iniciar.sh -s semana04             # simulación + teleop + detector de color
iniciar.sh -w maze_1_6x5_victimas  # otro mundo
```

La primera vez, corré con `-b` y esperá a que termine antes de usar el resto.

## 2. A mano (si no querés el script)

En el host:

```bash
cd ~/challenge_jar_2026/yahboom_rosmaster/dockerfiles && ./container.sh start
```

Compilar (una sola vez, o al agregar paquetes):

```bash
./container.sh build
```

Una terminal por proceso, cada una con:

```bash
./container.sh enter
```

| terminal | comando adentro |
|---|---|
| Sim | `ros2 launch jar_bringup sim.launch.py world:=laberinto_simple_victimas motion_profile:=ideal` |
| Teleop | `ros2 launch jar_bringup teleop.launch.py` |
| Prueba | `ros2 run jar_bringup drive_check` (tiene que decir `RESULT: PASS`) |

Cerrá el teleop antes de usar `drive_check`: los dos publican en `/cmd_vel`.
Teclas del teleop: `w/s` adelante/atrás · `a/d` costado · `j/l` girar · espacio frena.

## 3. Un workshop (ejemplo: semana 04)

Con la Sim ya corriendo, adentro del contenedor:

```bash
colcon build --symlink-install --packages-select deteccion_color && source install/setup.bash
```

```bash
ros2 run deteccion_color detector
```

Parte 2, cámara más LiDAR: `ros2 run deteccion_color detector_scan`.
Verificá con `ros2 topic echo /rojo_detectado` (o `/scan_rojo` en la parte 2).

Los `.py` no necesitan recompilar con `--symlink-install`; solo cuando agregás
archivos o entry points nuevos. Los archivos de los workshops traen `TODO` a
propósito: sin completarlos el nodo no hace nada.

## 4. Apagar

Ctrl+C en cada pestaña (nunca `kill -9`), `exit`, y en el host:

```bash
cd ~/challenge_jar_2026/yahboom_rosmaster/dockerfiles && ./container.sh stop
```

## Si falla

| síntoma | solución |
|---|---|
| hay `ign gazebo -s` pero no se ven ventanas | el launch arrancó sin `DISPLAY`. Usá `iniciar.sh` o corré desde una terminal del escritorio |
| `could not connect to display` / `authorization required` | `export DISPLAY=:0 XAUTHORITY=$(ls /run/user/$(id -u)/.mutter-Xwaylandauth.* \| head -1)` antes de `enter` |
| robot blanco en RViz | RViz tiene que correr adentro del contenedor |
| `start` dice "already running" pero no ve tus archivos | contenedor viejo con otro montaje: `./container.sh clean` y `./container.sh start` |
| `drive_check` dice que hay otro publicador | cerrá el teleop |
| tópicos sin datos | cerrá todo y `rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*` |
