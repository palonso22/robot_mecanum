#!/usr/bin/env python3
"""Genera el escenario de práctica `pasillo_cajas`: un pasillo con cajas para probar el esquive.

    python3 practica/mundos/generar_pasillo_cajas.py

Escribe, junto a este archivo, el mundo de Gazebo (pasillo_cajas_victimas.world) y el mapa
(pasillo_cajas.pgm + .yaml) a partir de la misma geometría, así no quedan desalineados. Como en
la competencia, las cajas están en el mundo pero NO en el mapa: Nav2 las ve sólo por el LiDAR.

Pasillo recto de 6 m × 0.9 m; el robot larga en (0, 0) mirando a +x. De izquierda a derecha:

1. Cubo azul pegado arriba: hueco recto de ~0.50 m abajo (como al costado de la caja roja).
2. Cubo azul pegado abajo: hueco de ~0.55 m arriba (slalom con el anterior).
3. Cubo azul casi al medio: hueco recto de ~0.37 m abajo; arriba no pasa.
4. Punta de pared que baja del techo + cubo azul abajo a su derecha: hueco DIAGONAL de ~0.34 m
   entre la punta y la esquina del cubo. Es el que trababa al robot junto a la caja roja y al
   cubo azul de maze_1_6x5.
5. Caja roja (víctima) al fondo. La misión la reporta y vuelve: pasa todo otra vez al revés.

Las paredes tienen salientes chicos (en el mapa, como las esquinas de un laberinto) para que
AMCL pueda ubicarse a lo largo del pasillo.
"""
import math
from pathlib import Path

AQUI = Path(__file__).resolve().parent
NOMBRE = 'pasillo_cajas'
LADO_CAJA = 0.25
ALTO_PARED = 0.5

# Paredes: (nombre, cx, cy, largo_x, ancho_y)
PAREDES = [
    ('pared_norte', 2.5, 0.5, 6.2, 0.1),
    ('pared_sur', 2.5, -0.5, 6.2, 0.1),
    ('pared_oeste', -0.55, 0.0, 0.1, 1.1),
    ('pared_este', 5.55, 0.0, 0.1, 1.1),
    ('punta_pared', 4.0, 0.25, 0.1, 0.4),        # baja del techo hasta y = 0.05
    # Salientes de 0.2 × 0.08 m en las paredes, lejos de los cubos: referencias a lo largo
    # del pasillo para AMCL. Sin ellas el pasillo es liso, AMCL perdía la x (hasta 1.9 m) y
    # el costmap dibujaba las paredes del fondo atravesando el pasillo.
    ('saliente_n1', 0.0, 0.41, 0.2, 0.08),
    ('saliente_n2', 2.5, 0.41, 0.2, 0.08),
    ('saliente_s1', 0.5, -0.41, 0.2, 0.08),
    ('saliente_s2', 3.6, -0.41, 0.2, 0.08),
    ('saliente_s3', 5.0, -0.41, 0.2, 0.08),
]
# Cajas: (nombre del link, cx, cy). `cuadrado_rojo_*` = víctima (tools/mundos.py).
CAJAS = [
    ('cuadrado_azul_1', 1.0, 0.17),
    ('cuadrado_azul_2', 2.0, -0.23),
    ('cuadrado_azul_3', 3.0, 0.05),
    ('cuadrado_azul_4', 4.40, -0.32),
    ('cuadrado_rojo_1', 5.2, 0.2),
]
COLOR = {'rojo': '0.8 0.05 0.05 1', 'azul': '0.05 0.05 0.8 1'}

# Mapa
RES = 0.05
X0, Y0, X1, Y1 = -0.75, -0.75, 5.75, 0.75


def caja_sdf(nombre, cx, cy, sx, sy, sz, color):
    return f"""      <link name='{nombre}'>
        <pose>{cx} {cy} {sz / 2} 0 0 0</pose>
        <collision name='collision'>
          <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        </collision>
        <visual name='visual'>
          <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <material>
            <ambient>{color}</ambient>
            <diffuse>{color}</diffuse>
            <specular>0.1 0.1 0.1 1</specular>
          </material>
        </visual>
      </link>
"""


def mundo():
    paredes = ''.join(caja_sdf(n, cx, cy, sx, sy, ALTO_PARED, '0.55 0.35 0.2 1')
                      for n, cx, cy, sx, sy in PAREDES)
    cajas = ''.join(caja_sdf(n, cx, cy, LADO_CAJA, LADO_CAJA, 0.3,
                             COLOR['rojo' if 'rojo' in n else 'azul'])
                    for n, cx, cy in CAJAS)
    return f"""<?xml version="1.0" ?>
<!-- Generado por generar_pasillo_cajas.py: no editar a mano. -->
<sdf version="1.6">
  <world name="{NOMBRE}">
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene>
      <shadows>false</shadows>
      <ambient>0.4 0.4 0.4 1</ambient>
      <background>1 1 1 1</background>
      <grid>false</grid>
    </scene>
    <include>
      <uri>model://sun</uri>
    </include>
    <model name="piso">
      <static>1</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>10 4</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>10 4</size></plane></geometry>
          <material>
            <ambient>0.76 0.6 0.42 1</ambient>
            <diffuse>0.76 0.6 0.42 1</diffuse>
          </material>
        </visual>
      </link>
      <pose>2.5 0 0 0 0 0</pose>
    </model>
    <model name="pasillo">
      <static>1</static>
{paredes}    </model>
    <model name="marcas_color">
      <static>1</static>
{cajas}    </model>
  </world>
</sdf>
"""


def mapa():
    ancho = int(round((X1 - X0) / RES))
    alto = int(round((Y1 - Y0) / RES))
    filas = []
    for i in range(alto):                       # fila 0 de la imagen = arriba (y máxima)
        y = Y1 - (i + 0.5) * RES
        fila = bytearray()
        for j in range(ancho):
            x = X0 + (j + 0.5) * RES
            pared = any(abs(x - cx) <= sx / 2 and abs(y - cy) <= sy / 2
                        for _, cx, cy, sx, sy in PAREDES)
            adentro = -0.5 < x < 5.5 and -0.45 < y < 0.45
            # Afuera del pasillo, ocupado: con free_thresh 0.25 el gris 205 se leería libre.
            fila.append(254 if adentro and not pared else 0)
        filas.append(bytes(fila))
    return ancho, alto, b''.join(filas)


def huecos():
    """Huecos que deja cada caja, para el docstring y para revisar a mano."""
    for n, cx, cy in CAJAS:
        abajo = (cy - LADO_CAJA / 2) - (-0.45)
        arriba = 0.45 - (cy + LADO_CAJA / 2)
        print(f'{n}: hueco abajo {abajo:.3f} m, arriba {arriba:.3f} m')
    _, cx4, cy4 = CAJAS[3]
    punta = (4.05, 0.05)
    esquina = (cx4 - LADO_CAJA / 2, cy4 + LADO_CAJA / 2)
    print(f'diagonal punta-cubo 4: {math.dist(punta, esquina):.3f} m')


def main():
    (AQUI / f'{NOMBRE}_victimas.world').write_text(mundo())
    ancho, alto, datos = mapa()
    (AQUI / f'{NOMBRE}.pgm').write_bytes(f'P5\n{ancho} {alto}\n255\n'.encode() + datos)
    (AQUI / f'{NOMBRE}.yaml').write_text(
        f'image: {NOMBRE}.pgm\nmode: trinary\nresolution: {RES}\norigin: [{X0}, {Y0}, 0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    huecos()


if __name__ == '__main__':
    main()
