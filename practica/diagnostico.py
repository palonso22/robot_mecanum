#!/usr/bin/env python3
"""Diagnóstico de movimiento: ¿por qué el robot anda lento o se queda quieto?

    diagnostico.py --salida diag.csv        graba a 5 Hz hasta que lo cortan (Ctrl+C)
    diagnostico.py --resumir diag.csv [--log equipo.log]   imprime el resumen

Por cada muestra guarda el estado de la misión, quién manda en el supervisor, qué
pide la fuente activa, qué sale a /cmd_vel, el hueco libre y la escala del freno,
lo que pide Nav2, la velocidad real de /odom y el error de localización (pose de AMCL,
TF map→base_footprint, contra la pose real de Gazebo). Si el robot queda quieto más de 10 s
explorando o regresando, guarda una foto (costmaps global y local alrededor del robot, plan de
Nav2 y poses) en fotos.jsonl, junto al CSV, para ver por qué no avanza. Las columnas `_v` son
rapidez (sin signo); las `_vx`/`_vy` del final conservan el signo, para ver si Nav2
alterna entre avanzar y retroceder. El resumen separa el
tiempo después de localizar en: nadie pide velocidad, Nav2 pide cero, el supervisor
frena, se mueve a velocidad plena. Es una herramienta de práctica: no forma parte
del software de competencia.
"""
import argparse
import csv
import json
import math
import re
import sys

CAMPOS = ['t', 'mision', 'fuente', 'pedido_v', 'pedido_w', 'salida_v', 'salida_w', 'hueco',
          'escala', 'nav_v', 'nav_w', 'nav_edad', 'odom_v', 'odom_w',
          'real_x', 'real_y', 'err_loc', 'err_yaw',
          'nav_vx', 'nav_vy', 'salida_vx', 'salida_vy', 'odom_vx', 'odom_vy']


def grabar(salida):
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from nav_msgs.msg import OccupancyGrid, Path
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener

    def yaw_de(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    class Grabador(Node):
        def __init__(self):
            super().__init__('diagnostico_movimiento',
                             parameter_overrides=[rclpy.parameter.Parameter(
                                 'use_sim_time', rclpy.Parameter.Type.BOOL, True)])
            self.sup, self.mision, self.nav, self.t_nav, self.odom = {}, {}, None, None, None
            self.create_subscription(String, '/jar/supervisor/estado', self.al_sup, 10)
            self.create_subscription(String, '/jar/mision/estado', self.al_mision, 10)
            self.create_subscription(Twist, '/jar/cmd_vel_nav', self.al_nav, 10)
            self.create_subscription(Odometry, '/odom', self.al_odom, 10)
            # Pose real del simulador (marco del mundo = `map` en los mundos de práctica).
            self.real = None
            self.create_subscription(Odometry, '/ground_truth/odom', self.al_real, 10)
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
            # Fotos del costmap cuando el robot se traba.
            qos_mapa = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.costmaps, self.plan = {}, None
            for nombre in ('global', 'local'):
                self.create_subscription(
                    OccupancyGrid, f'/{nombre}_costmap/costmap',
                    lambda m, n=nombre: self.costmaps.__setitem__(n, m), qos_mapa)
            self.create_subscription(Path, '/plan', lambda m: setattr(self, 'plan', m), 10)
            self.quieto_desde, self.ultima_foto = None, -1e9
            self.fotos = open(str(salida).rsplit('/', 1)[0] + '/fotos.jsonl'
                              if '/' in str(salida) else 'fotos.jsonl', 'w')
            self.archivo = open(salida, 'w', newline='')
            self.csv = csv.writer(self.archivo)
            self.csv.writerow(CAMPOS)
            self.create_timer(0.2, self.muestra)

        def ahora(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def al_sup(self, m):
            try:
                self.sup = json.loads(m.data)
            except ValueError:
                pass

        def al_mision(self, m):
            try:
                self.mision = json.loads(m.data)
            except ValueError:
                pass

        def al_nav(self, m):
            self.nav, self.t_nav = m, self.ahora()

        def al_odom(self, m):
            self.odom = m.twist.twist

        def al_real(self, m):
            self.real = m.pose.pose

        def error_localizacion(self):
            if self.real is None:
                return '', '', '', ''
            rx, ry = self.real.position.x, self.real.position.y
            try:
                tf = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            except Exception:  # noqa: BLE001 - AMCL todavía no publica map→odom
                return round(rx, 3), round(ry, 3), '', ''
            t = tf.transform
            err = math.hypot(t.translation.x - rx, t.translation.y - ry)
            dyaw = yaw_de(t.rotation) - yaw_de(self.real.orientation)
            dyaw = abs(math.atan2(math.sin(dyaw), math.cos(dyaw)))
            return round(rx, 3), round(ry, 3), round(err, 3), round(dyaw, 3)

        def recorte(self, m, cx, cy, radio=1.0):
            """Costmap alrededor de (cx, cy) en su propio marco, como filas de texto."""
            i = m.info
            celdas = int(radio / i.resolution)
            j0 = int((cx - i.origin.position.x) / i.resolution) - celdas
            i0 = int((cy - i.origin.position.y) / i.resolution) - celdas
            filas = []
            for fi in range(i0 + 2 * celdas, i0 - 1, -1):          # arriba = y máxima
                fila = ''
                for fj in range(j0, j0 + 2 * celdas + 1):
                    if not (0 <= fi < i.height and 0 <= fj < i.width):
                        fila += ' '
                        continue
                    v = m.data[fi * i.width + fj]
                    fila += ('?' if v < 0 else '#' if v >= 100 else 'i' if v >= 99
                             else '+' if v >= 50 else '-' if v > 0 else '.')
                filas.append(fila)
            return {'marco': m.header.frame_id, 'res': i.resolution,
                    'esquina': [i.origin.position.x + j0 * i.resolution,
                                i.origin.position.y + i0 * i.resolution], 'filas': filas}

        def foto(self, t):
            def pose(destino):
                try:
                    tf = self.tf.lookup_transform(destino, 'base_footprint', rclpy.time.Time())
                except Exception:  # noqa: BLE001
                    return None
                return [round(tf.transform.translation.x, 3), round(tf.transform.translation.y, 3),
                        round(yaw_de(tf.transform.rotation), 3)]
            en_map, en_odom = pose('map'), pose('odom')
            registro = {'t': round(t, 1), 'mision': self.mision.get('estado'),
                        'pose_map': en_map, 'pose_odom': en_odom,
                        'real': None if self.real is None else
                        [round(self.real.position.x, 3), round(self.real.position.y, 3)],
                        'supervisor': self.sup}
            if self.plan is not None:
                registro['plan'] = [[round(p.pose.position.x, 2), round(p.pose.position.y, 2)]
                                    for p in self.plan.poses[::5]]
            for nombre, centro in (('global', en_map), ('local', en_odom)):
                if nombre in self.costmaps and centro is not None:
                    registro[nombre] = self.recorte(self.costmaps[nombre], centro[0], centro[1])
            self.fotos.write(json.dumps(registro) + '\n')
            self.fotos.flush()

        def muestra(self):
            if not self.sup or self.odom is None:
                return
            t = self.ahora()
            # Trabado = no se desplaza (pose real), aunque gire con las recuperaciones de Nav2.
            pos = None if self.real is None else (self.real.position.x, self.real.position.y)
            if (pos is None or self.mision.get('estado') not in ('explorando', 'regresando')
                    or self.quieto_desde is None
                    or math.dist(pos, self.quieto_desde[1]) > 0.03):
                self.quieto_desde = None if pos is None else (t, pos)
            elif t - self.quieto_desde[0] > 10.0 and t - self.ultima_foto > 20.0:
                self.ultima_foto = t
                self.foto(t)
            p, s = self.sup.get('pedido', [0, 0, 0]), self.sup.get('salida', [0, 0, 0])
            nav_v = nav_w = edad = nav_vx = nav_vy = ''
            if self.nav is not None:
                nav_v = round(math.hypot(self.nav.linear.x, self.nav.linear.y), 3)
                nav_vx, nav_vy = round(self.nav.linear.x, 3), round(self.nav.linear.y, 3)
                nav_w = round(self.nav.angular.z, 3)
                edad = round(self.ahora() - self.t_nav, 2)
            self.csv.writerow([
                round(self.ahora(), 2), self.mision.get('estado', ''), self.sup.get('fuente'),
                round(math.hypot(p[0], p[1]), 3), p[2], round(math.hypot(s[0], s[1]), 3), s[2],
                self.sup.get('hueco_m'), self.sup.get('escala_freno'), nav_v, nav_w, edad,
                round(math.hypot(self.odom.linear.x, self.odom.linear.y), 3),
                round(self.odom.angular.z, 3), *self.error_localizacion(),
                nav_vx, nav_vy, round(s[0], 3), round(s[1], 3),
                round(self.odom.linear.x, 3), round(self.odom.linear.y, 3)])
            self.archivo.flush()

    rclpy.init()
    nodo = Grabador()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.archivo.close()


def numero(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def resumir(ruta, log=None):
    with open(ruta) as f:
        filas = list(csv.DictReader(f))
    activas = [r for r in filas if r['mision'] in ('explorando', 'orientando', 'regresando', 'ajustando')]
    print(f'Muestras: {len(filas)} en total, {len(activas)} después de localizar')
    if not activas:
        print('No hubo tiempo navegando: ¿la misión no salió de LOCALIZANDO?')
        return
    clases = {'nadie pide velocidad': 0, 'Nav2 pide cero o casi cero': 0,
              'el supervisor frena del todo': 0, 'el supervisor frena en parte': 0,
              'se mueve sin freno': 0, 'la misión gira u orienta': 0}
    vel_odom, vel_nav = [], []
    for r in activas:
        fuente, escala = r['fuente'], numero(r['escala']) or 0.0
        pedido_v, pedido_w = numero(r['pedido_v']) or 0.0, abs(numero(r['pedido_w']) or 0.0)
        if fuente in ('None', '', None):
            clases['nadie pide velocidad'] += 1
        elif fuente == 'mision':
            clases['la misión gira u orienta'] += 1
        elif pedido_v < 0.02 and pedido_w < 0.05:
            clases['Nav2 pide cero o casi cero'] += 1
        elif escala <= 0.01:
            clases['el supervisor frena del todo'] += 1
        elif escala < 0.99:
            clases['el supervisor frena en parte'] += 1
        else:
            clases['se mueve sin freno'] += 1
        if fuente == 'nav':
            vel_nav.append(pedido_v)
            vel_odom.append(numero(r['odom_v']) or 0.0)
    total = len(activas)
    print('\nTiempo navegando, por causa:')
    for nombre, n in sorted(clases.items(), key=lambda kv: -kv[1]):
        print(f'  {100.0 * n / total:5.1f} %  {nombre}')
    if vel_nav:
        print(f'\nCon Nav2 al mando: pide {sum(vel_nav) / len(vel_nav):.3f} m/s en promedio, '
              f'el robot hace {sum(vel_odom) / len(vel_odom):.3f} m/s (odometría)')
    huecos = [numero(r['hueco']) for r in activas if numero(r['hueco']) is not None]
    if huecos:
        huecos.sort()
        print(f'Hueco libre adelante (supervisor): mediana {huecos[len(huecos) // 2]:.2f} m, '
              f'mínimo {huecos[0]:.2f} m')
    errores = [numero(r.get('err_loc')) for r in activas if numero(r.get('err_loc')) is not None]
    if errores:
        errores.sort()
        malos = sum(1 for e in errores if e > 0.10)
        print(f'Error de localización (AMCL contra Gazebo): mediana {errores[len(errores) // 2]:.3f} m, '
              f'máximo {errores[-1]:.3f} m, más de 10 cm en {100.0 * malos / len(errores):.1f} %')
    # Avance/retroceso: cuántas veces Nav2 da vuelta el signo de vx (con un umbral para no
    # contar el ruido alrededor de cero). Muchas inversiones = el controlador oscila en el lugar.
    signos = []
    for r in activas:
        vx = numero(r.get('nav_vx'))
        if r['fuente'] == 'nav' and vx is not None and abs(vx) > 0.02:
            signos.append(vx > 0)
    if signos:
        inversiones = sum(1 for a, b in zip(signos, signos[1:]) if a != b)
        atras = sum(1 for s in signos if not s)
        print(f'Nav2 retrocede en {100.0 * atras / len(signos):.1f} % de las muestras y '
              f'da vuelta el sentido {inversiones} veces')
    edades = [numero(r['nav_edad']) for r in activas if numero(r['nav_edad']) is not None]
    if edades:
        viejos = sum(1 for e in edades if e > 0.3)
        print(f'Comandos de Nav2 con más de 0,3 s simulados de antigüedad: '
              f'{100.0 * viejos / len(edades):.1f} % de las muestras')
    if log:
        print('\nEn el log del equipo:')
        try:
            texto = open(log, errors='replace').read()
        except OSError:
            texto = ''
        for patron, que in [(r'missed its desired rate', 'el controlador no llega a 20 Hz'),
                            (r'Failed to make progress', 'Nav2 sin progreso'),
                            (r'No valid trajectories|Resulting plan has 0 poses|No valid control',
                             'DWB sin trayectorias válidas'),
                            (r'Failed to create a plan|Planning algorithm .* failed', 'planner falló'),
                            (r'Running (spin|backup|wait)|Attempting (Spin|BackUp|Wait)',
                             'recuperaciones de Nav2'),
                            (r'Goal failed', 'goals fallidos'),
                            (r'Goal succeeded|Reached the goal', 'goals logrados')]:
            print(f'  {len(re.findall(patron, texto)):5d}  {que}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--salida')
    ap.add_argument('--resumir')
    ap.add_argument('--log')
    a = ap.parse_args()
    if a.salida:
        grabar(a.salida)
    elif a.resumir:
        resumir(a.resumir, a.log)
    else:
        ap.print_help()
        sys.exit(2)


if __name__ == '__main__':
    main()
