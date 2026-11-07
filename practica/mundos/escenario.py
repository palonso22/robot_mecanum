"""Escritura de escenarios de práctica: mundo de Gazebo + mapa (pgm/yaml) de la misma geometría.

Las paredes van al mundo y al mapa; las cajas (víctimas `cuadrado_rojo_*`) y los
distractores (`cuadrado_azul_*`, `distractor_*`) sólo al mundo, como en la competencia: Nav2
los ve por el LiDAR.

    paredes: [(nombre, cx, cy, largo_x, ancho_y), ...]
    cajas:   [(nombre, cx, cy), ...] o [(nombre, cx, cy, forma, lado, color[, alto]), ...] con
             forma 'caja' o 'cilindro' y color 'rojo', 'azul', 'amarillo', 'verde' o 'gris'
"""
from pathlib import Path

LADO_CAJA = 0.25
ALTO_PARED = 0.5
COLOR = {'rojo': '0.8 0.05 0.05 1', 'azul': '0.05 0.05 0.8 1', 'amarillo': '0.9 0.8 0.1 1',
         'verde': '0.1 0.6 0.15 1', 'gris': '0.5 0.5 0.5 1'}


def cilindro_sdf(nombre, cx, cy, radio, alto, color):
    return f"""      <link name='{nombre}'>
        <pose>{cx:.4f} {cy:.4f} {alto / 2} 0 0 0</pose>
        <collision name='collision'>
          <geometry><cylinder><radius>{radio}</radius><length>{alto}</length></cylinder></geometry>
        </collision>
        <visual name='visual'>
          <geometry><cylinder><radius>{radio}</radius><length>{alto}</length></cylinder></geometry>
          <material>
            <ambient>{color}</ambient>
            <diffuse>{color}</diffuse>
            <specular>0.1 0.1 0.1 1</specular>
          </material>
        </visual>
      </link>
"""


def marca_sdf(c):
    """Una víctima o distractor: (nombre, cx, cy) cubo de práctica, o con forma/lado/color y,
    opcional, el alto (0.3 m si no se da; más bajo que el LiDAR, ~0.18 m, no lo ve)."""
    if len(c) == 3:
        n, cx, cy = c
        return caja_sdf(n, cx, cy, LADO_CAJA, LADO_CAJA, 0.3,
                        COLOR['rojo' if 'rojo' in n else 'azul'])
    n, cx, cy, forma, lado, color = c[:6]
    alto = c[6] if len(c) > 6 else 0.3
    if forma == 'cilindro':
        return cilindro_sdf(n, cx, cy, lado / 2, alto, COLOR[color])
    return caja_sdf(n, cx, cy, lado, lado, alto, COLOR[color])


def caja_sdf(nombre, cx, cy, sx, sy, sz, color):
    return f"""      <link name='{nombre}'>
        <pose>{cx:.4f} {cy:.4f} {sz / 2} 0 0 0</pose>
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


def mundo_sdf(nombre, paredes, cajas, centro_piso, tam_piso):
    muros = ''.join(caja_sdf(n, cx, cy, sx, sy, ALTO_PARED, '0.55 0.35 0.2 1')
                    for n, cx, cy, sx, sy in paredes)
    marcas = ''.join(marca_sdf(c) for c in cajas)
    px, py = centro_piso
    sx, sy = tam_piso
    return f"""<?xml version="1.0" ?>
<!-- Generado por practica/mundos: no editar a mano. -->
<sdf version="1.6">
  <world name="{nombre}">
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
          <geometry><plane><normal>0 0 1</normal><size>{sx} {sy}</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{sx} {sy}</size></plane></geometry>
          <material>
            <ambient>0.76 0.6 0.42 1</ambient>
            <diffuse>0.76 0.6 0.42 1</diffuse>
          </material>
        </visual>
      </link>
      <pose>{px} {py} 0 0 0 0</pose>
    </model>
    <model name="laberinto">
      <static>1</static>
{muros}    </model>
    <model name="marcas_color">
      <static>1</static>
{marcas}    </model>
  </world>
</sdf>
"""


def escribir(carpeta, nombre, paredes, cajas, limites, adentro, res=0.05):
    """Escribe `<nombre>_victimas.world`, `<nombre>.pgm` y `<nombre>.yaml` en `carpeta`.

    `limites` = (x0, y0, x1, y1) del mapa; `adentro(x, y)` dice qué es interior del
    laberinto (lo de afuera queda ocupado: con free_thresh 0.25 un gris se leería libre).
    """
    carpeta = Path(carpeta)
    x0, y0, x1, y1 = limites
    centro = ((x0 + x1) / 2, (y0 + y1) / 2)
    (carpeta / f'{nombre}_victimas.world').write_text(
        mundo_sdf(nombre, paredes, cajas, centro, (x1 - x0 + 2, y1 - y0 + 2)))
    ancho, alto = int(round((x1 - x0) / res)), int(round((y1 - y0) / res))
    filas = []
    for i in range(alto):                         # fila 0 de la imagen = arriba (y máxima)
        y = y1 - (i + 0.5) * res
        fila = bytearray()
        for j in range(ancho):
            x = x0 + (j + 0.5) * res
            pared = any(abs(x - cx) <= sx / 2 and abs(y - cy) <= sy / 2
                        for _, cx, cy, sx, sy in paredes)
            fila.append(254 if adentro(x, y) and not pared else 0)
        filas.append(bytes(fila))
    (carpeta / f'{nombre}.pgm').write_bytes(f'P5\n{ancho} {alto}\n255\n'.encode()
                                            + b''.join(filas))
    (carpeta / f'{nombre}.yaml').write_text(
        f'image: {nombre}.pgm\nmode: trinary\nresolution: {res}\norigin: [{x0}, {y0}, 0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
