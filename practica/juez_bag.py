#!/usr/bin/env python3
"""Juez para un bag del robot real: localización, percepción y reportes contra cajas conocidas.

Lo levanta practica/probar_bag.sh; al cortarlo con Ctrl+C (SIGINT) escribe en `salida`:
- resumen.md: puntaje, error de cada reporte y candidato, y cómo calzó el LiDAR con el mapa;
- serie.csv: por scan, la pose de AMCL y la fracción de puntos del LiDAR sobre las paredes;
- mapa.png: el mapa con el camino según AMCL, las cajas reales, los candidatos y los reportes.

Calce del LiDAR: fracción de los puntos (a menos de `alcance_calce_m`) que caen a menos de
`tolerancia_calce_m` de una pared del mapa, con la pose de AMCL. Con AMCL bien, da alto (las
cajas no están en el mapa: nunca llega a 1); cuando AMCL se pierde, se desploma.

Reportes: como la misión, publica en /victimas cada objetivo confirmado de /jar/objetivos (a
más de 0.35 m de los ya reportados), hasta N = cantidad de cajas rojas. Puntaje como
evaluador_victimas (semana 10): 100 a 0.25 m o menos, 50 hasta 0.5 m.
"""
import csv
import json
import math
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from jar_supervisor.logica import matriz_de_cuaternion

QOS_MAPA = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)
RADIO_UNION = 0.35


def pares(lista):
    return [(lista[i], lista[i + 1]) for i in range(0, len(lista) - 1, 2)]


def puntaje(reportes, victimas):
    """Puntos por víctima como evaluador_victimas: cada reporte va a la caja más cercana
    (≤ 0.5 m) y cada caja se queda con su reporte más cercano."""
    mejor = [math.inf] * len(victimas)
    for x, y in reportes:
        d = [math.hypot(x - vx, y - vy) for vx, vy in victimas]
        k = int(np.argmin(d))
        if d[k] <= 0.5:
            mejor[k] = min(mejor[k], d[k])
    puntos = [100 if d <= 0.25 + 1e-9 else 50 if d <= 0.5 + 1e-9 else 0 for d in mejor]
    return puntos, mejor


class JuezBag(Node):

    def __init__(self):
        super().__init__('juez_bag')
        p = self.declare_parameter
        cajas = yaml.safe_load(Path(p('cajas', '').value).read_text())
        cajas = cajas['evaluador']['ros__parameters']
        self.victimas = pares(cajas['victimas'])
        self.distractores = pares(cajas['distractores'])
        self.salida = Path(p('salida', 'build/bag').value)
        self.alcance = p('alcance_calce_m', 3.0).value
        self.tolerancia = p('tolerancia_calce_m', 0.10).value

        self.mapa = None
        self.distancia = None       # distancia a la pared más cercana, por celda (m)
        self.scans = []
        self.serie = []             # (t, x, y, yaw, calce)
        self.reportes = []
        self.candidatos = []
        self.objetivos = []
        self.t0 = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(OccupancyGrid, '/map', self.al_mapa, QOS_MAPA)
        self.create_subscription(LaserScan, '/scan', self.al_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/jar/objetivos', self.al_objetivos, 10)
        self.create_subscription(String, '/jar/candidatos', self.al_candidatos, 10)
        self.pub = self.create_publisher(PointStamped, '/victimas', 10)
        self.create_timer(0.05, self.procesar_scans)

    def al_mapa(self, m):
        self.mapa = m
        grilla = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        libre = np.where(grilla >= 50, 0, 255).astype(np.uint8)
        self.distancia = cv2.distanceTransform(libre, cv2.DIST_L2, 5) * m.info.resolution

    def al_scan(self, scan):
        self.scans.append(scan)

    def al_candidatos(self, msg):
        self.candidatos = json.loads(msg.data)

    def al_objetivos(self, msg):
        self.objetivos = json.loads(msg.data)
        for o in self.objetivos:
            if len(self.reportes) >= len(self.victimas) or not o['confirmado']:
                continue
            if any(math.hypot(o['x'] - x, o['y'] - y) < RADIO_UNION for x, y, _ in self.reportes):
                continue
            t = self.get_clock().now()
            self.reportes.append((o['x'], o['y'], self.tiempo(t)))
            r = PointStamped()
            r.header.frame_id = 'map'
            r.header.stamp = t.to_msg()
            r.point.x, r.point.y = float(o['x']), float(o['y'])
            self.pub.publish(r)
            self.get_logger().info(f'reporte #{len(self.reportes)}: ({o["x"]:.2f}, {o["y"]:.2f})')

    def tiempo(self, t):
        s = t.nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = s
        return s - self.t0

    def procesar_scans(self):
        if self.mapa is None:
            return
        pendientes, self.scans = self.scans, []
        for scan in pendientes:
            sello = Time.from_msg(scan.header.stamp)
            try:
                tr = self.tf_buffer.lookup_transform('map', scan.header.frame_id, sello)
                base = self.tf_buffer.lookup_transform('map', 'base_footprint', sello)
            except Exception:
                if (self.get_clock().now() - sello).nanoseconds < 1e9:
                    self.scans.append(scan)         # la TF todavía no llegó: reintentar
                continue
            r = np.asarray(scan.ranges)
            a = scan.angle_min + scan.angle_increment * np.arange(len(r))
            ok = np.isfinite(r) & (r > scan.range_min) & (r < min(scan.range_max, self.alcance))
            pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum())])
            q, v = tr.transform.rotation, tr.transform.translation
            en_mapa = matriz_de_cuaternion(q.x, q.y, q.z, q.w) @ pts
            info = self.mapa.info
            u = ((en_mapa[0] + v.x - info.origin.position.x) / info.resolution).astype(int)
            w = ((en_mapa[1] + v.y - info.origin.position.y) / info.resolution).astype(int)
            dentro = (u >= 0) & (u < info.width) & (w >= 0) & (w < info.height)
            calce = (float(np.mean(self.distancia[w[dentro], u[dentro]] <= self.tolerancia))
                     if dentro.any() else 0.0)
            calce *= dentro.mean() if len(dentro) else 0.0     # puntos fuera del mapa: no calzan
            qb, pb = base.transform.rotation, base.transform.translation
            yaw = math.atan2(2 * (qb.w * qb.z + qb.x * qb.y), 1 - 2 * (qb.y ** 2 + qb.z ** 2))
            self.serie.append((self.tiempo(sello), pb.x, pb.y, yaw, calce))

    # ---------- resumen ----------

    def escribir(self):
        self.salida.mkdir(parents=True, exist_ok=True)
        with open(self.salida / 'serie.csv', 'w', newline='') as f:
            csv.writer(f).writerows([('t', 'x', 'y', 'yaw', 'calce')] + [
                tuple(round(v, 3) for v in fila) for fila in self.serie])
        puntos, dist = puntaje([(x, y) for x, y, _ in self.reportes], self.victimas)
        calce = np.array([s[4] for s in self.serie]) if self.serie else np.zeros(1)
        lineas = [f'## Bag: total {sum(puntos)} | víctimas ' + ' '.join(
            f'V{k + 1}:{p}' for k, p in enumerate(puntos)), '']
        for k, ((vx, vy), d) in enumerate(zip(self.victimas, dist)):
            lineas.append(f'- V{k + 1} en ({vx:.2f}, {vy:.2f}): reporte más cercano a '
                          f'{d:.2f} m' if math.isfinite(d) else
                          f'- V{k + 1} en ({vx:.2f}, {vy:.2f}): sin reporte')
        lineas += ['', '| Reporte | t (s) | x | y | caja más cercana | distancia (m) |',
                   '| ---: | ---: | ---: | ---: | --- | ---: |']
        for k, (x, y, t) in enumerate(self.reportes):
            nombre, d = self.mas_cercana(x, y)
            lineas.append(f'| {k + 1} | {t:.1f} | {x:.2f} | {y:.2f} | {nombre} | {d:.2f} |')
        lineas += ['', '| Candidato | estado | rojo/no rojo | x | y | caja más cercana | distancia (m) |',
                   '| ---: | --- | --- | ---: | ---: | --- | ---: |']
        for c in self.candidatos:
            nombre, d = self.mas_cercana(c['x'], c['y'])
            lineas.append(f"| {c['id']} | {c['estado']} | {c['rojo']}/{c['no_rojo']} | "
                          f"{c['x']:.2f} | {c['y']:.2f} | {nombre} | {d:.2f} |")
        malos = calce < 0.5
        lineas += ['', f'Localización: {len(self.serie)} scans; calce del LiDAR con el mapa '
                   f'(fracción de puntos a ≤ {self.tolerancia:.2f} m de una pared): mediana '
                   f'{np.median(calce):.2f}, p10 {np.percentile(calce, 10):.2f}, mínimo '
                   f'{calce.min():.2f}; {100 * malos.mean():.0f} % de los scans por debajo de 0.5.']
        if self.serie and malos.any():
            t_malo = [s[0] for s, m in zip(self.serie, malos) if m]
            lineas.append(f'Primer scan con calce < 0.5 a los {t_malo[0]:.1f} s; '
                          f'último a los {t_malo[-1]:.1f} s.')
        (self.salida / 'resumen.md').write_text('\n'.join(lineas) + '\n')
        self.dibujar()
        print('\n'.join(lineas))

    def mas_cercana(self, x, y):
        cajas = ([(f'V{k + 1}', c) for k, c in enumerate(self.victimas)]
                 + [(f'D{k + 1}', c) for k, c in enumerate(self.distractores)])
        return min(((n, math.hypot(x - cx, y - cy)) for n, (cx, cy) in cajas),
                   key=lambda e: e[1])

    def dibujar(self):
        if self.mapa is None:
            return
        info, escala = self.mapa.info, 8
        grilla = np.asarray(self.mapa.data, dtype=np.int16).reshape(info.height, info.width)
        img = np.full(grilla.shape + (3,), 255, np.uint8)
        img[grilla < 0] = (200, 200, 200)
        img[grilla >= 50] = (0, 0, 0)
        img = cv2.resize(np.flipud(img), None, fx=escala, fy=escala,
                         interpolation=cv2.INTER_NEAREST)          # y del mapa hacia arriba
        alto = img.shape[0]

        def px(x, y):
            return (int((x - info.origin.position.x) / info.resolution * escala),
                    alto - int((y - info.origin.position.y) / info.resolution * escala))
        camino = [px(s[1], s[2]) for s in self.serie]
        for a, b, s in zip(camino, camino[1:], self.serie[1:]):
            color = (0, 160, 0) if s[4] >= 0.5 else (0, 0, 255)      # verde: calza; rojo: no
            cv2.line(img, a, b, color, 1)
        lado = int(0.18 / info.resolution * escala / 2)
        for x, y in self.victimas:
            cv2.rectangle(img, np.subtract(px(x, y), lado), np.add(px(x, y), lado), (0, 0, 220), 2)
            cv2.circle(img, px(x, y), int(0.25 / info.resolution * escala), (0, 0, 220), 1)
        for x, y in self.distractores:
            cv2.rectangle(img, np.subtract(px(x, y), lado), np.add(px(x, y), lado), (200, 0, 0), 2)
        colores = {'victima': (0, 0, 255), 'descartado': (255, 80, 0)}
        for c in self.candidatos:
            cv2.circle(img, px(c['x'], c['y']), 4, colores.get(c['estado'], (128, 128, 128)), -1)
        for k, (x, y, _) in enumerate(self.reportes):
            cv2.drawMarker(img, px(x, y), (0, 140, 255), cv2.MARKER_CROSS, 14, 2)
            cv2.putText(img, str(k + 1), np.add(px(x, y), 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 140, 255), 1)
        cv2.imwrite(str(self.salida / 'mapa.png'), img)


def main():
    rclpy.init()
    nodo = JuezBag()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    nodo.procesar_scans()
    nodo.escribir()
    nodo.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
