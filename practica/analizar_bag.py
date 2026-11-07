#!/usr/bin/env python3
"""Mide un bag del robot real sin reproducirlo: odometría contra IMU y LiDAR, y el detector de rojo.

    python3 practica/analizar_bag.py ~/rosmaster_ws/bags/laberinto_victimas [--salida DIR]

Lee el bag con rosbag2_py (no publica nada: se puede correr con una simulación andando).

- Giro: suma el giro de /odom y el de /imu/data (pasado al marco del robot con /tf_static) en
  los tramos en que el robot gira; el cociente IMU/odom es la escala de giro de la odometría.
- Avance: en los tramos rectos, compara lo que avanzó /odom con lo que cambió el rayo del LiDAR
  hacia atrás (o hacia adelante) del robot; el cociente es la escala de avance.
- Rojo: pasa segmentar_rojo (los mismos parámetros que params.yaml) por cada imagen y cuenta
  detecciones, tamaños y cuántas caen mientras el robot gira. Guarda algunas imágenes con los
  blobs marcados en DIR.
"""
import argparse
import math
from pathlib import Path

import cv2
import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

from jar_percepcion.color import ConfigColor, segmentar_rojo
from jar_supervisor.logica import Config, Supervisor, matriz_de_cuaternion

PARAMS = Path(__file__).resolve().parents[1] / 'src/equipo_jar/params/params.yaml'
GIRO_MIN = 0.15         # rad/s: por encima, el robot "está girando"
AVANCE_MIN = 0.03       # m/s


def leer(ruta, topics):
    lector = SequentialReader()
    lector.open(StorageOptions(uri=str(ruta), storage_id='sqlite3'),
                ConverterOptions('cdr', 'cdr'))
    tipos = {t.name: get_message(t.type) for t in lector.get_all_topics_and_types()}
    while lector.has_next():
        topic, datos, t = lector.read_next()
        if topic in topics:
            yield topic, deserialize_message(datos, tipos[topic]), t * 1e-9


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def dif_angulo(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi


def config_color():
    cfg = ConfigColor()
    p = yaml.safe_load(PARAMS.read_text())['percepcion']['ros__parameters']
    for nombre in vars(cfg):
        if nombre in p:
            setattr(cfg, nombre, p[nombre])
    return cfg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--salida', default='build/bag')
    ap.add_argument('--fotos', type=int, default=12)
    a = ap.parse_args()
    salida = Path(a.salida)
    salida.mkdir(parents=True, exist_ok=True)
    cfg = config_color()

    estaticas, odom, imu, scans, imagenes = {}, [], [], [], []
    for topic, m, t in leer(a.bag, {'/tf_static', '/odom', '/imu/data', '/scan',
                                    '/cam_1/color/image_raw'}):
        if topic == '/tf_static':
            for tr in m.transforms:
                estaticas[tr.child_frame_id] = (tr.header.frame_id, tr.transform.rotation)
        elif topic == '/odom':
            tw = m.twist.twist
            odom.append((t, m.pose.pose.position.x, m.pose.pose.position.y,
                         yaw(m.pose.pose.orientation), tw.linear.x, tw.linear.y, tw.angular.z))
        elif topic == '/imu/data':
            w = m.angular_velocity
            imu.append((t, m.header.frame_id, np.array([w.x, w.y, w.z]),
                        m.header.stamp.sec + m.header.stamp.nanosec * 1e-9))
        elif topic == '/scan':
            scans.append((t, m.angle_min, m.angle_increment, np.asarray(m.ranges), m.range_max))
        else:
            imagenes.append((t, m))
    odom = np.array(odom)
    t0 = odom[0, 0]
    print(f'bag: {odom[-1, 0] - t0:.1f} s | odom {len(odom)} | imu {len(imu)} | '
          f'scan {len(scans)} | imágenes {len(imagenes)}')

    # --- giro ---
    marco_imu = imu[0][1]
    r_imu = np.eye(3)
    marco = marco_imu
    while marco in estaticas:                 # sube por /tf_static hasta el marco del robot
        padre, q = estaticas[marco]
        r_imu = matriz_de_cuaternion(q.x, q.y, q.z, q.w) @ r_imu
        marco = padre
        if marco in ('base_footprint', 'base_link'):
            break
    print(f'IMU en "{marco_imu}" → "{marco}"; z del IMU en el robot = {r_imu[:, 2].round(2)}')
    t_imu = np.array([x[0] for x in imu])
    wz_imu = np.array([(r_imu @ x[2])[2] for x in imu])
    # Todo el bag, integrando cada uno con sus propios stamps: por tramos se pierde la parte del
    # giro de la IMU que llega desfasada respecto de /odom.
    sello_imu = np.array([x[3] for x in imu])
    giro_imu = np.diff(sello_imu) * wz_imu[1:]
    giro_odom = np.array([dif_angulo(odom[k, 3], odom[k - 1, 3]) for k in range(1, len(odom))])
    d = math.degrees
    print(f'giro neto: odom {d(giro_odom.sum()):.0f}°, IMU {d(giro_imu.sum()):.0f}° → '
          f'{giro_imu.sum() / giro_odom.sum():.3f} | absoluto: odom {d(abs(giro_odom).sum()):.0f}°, '
          f'IMU {d(abs(giro_imu).sum()):.0f}° → escala_giro (IMU/odom) = '
          f'{abs(giro_imu).sum() / abs(giro_odom).sum():.3f}')

    # --- detector de patinamiento del supervisor, con la lógica real a 20 Hz ---
    sup = Supervisor(Config(), ['mision'])
    disparos, cortado, girando_t = [], 0, 0
    for t in np.arange(odom[0, 0], odom[-1, 0], 0.05):
        k = int(np.searchsorted(odom[:, 0], t, side='right')) - 1
        i = int(np.searchsorted(t_imu, t, side='right')) - 1
        if k < 0 or i < 0:
            continue
        sup.actualizar_giros(giro_odom=float(odom[k, 6]), giro_imu=float(wz_imu[i]))
        if sup._patinando(t):
            disparos.append((t - t0, odom[k, 6], wz_imu[i]))
        cortado += t < sup.sin_giro_hasta
        girando_t += abs(odom[k, 6]) > GIRO_MIN
    print(f'detector de patinamiento (sin patinamiento real conocido): {len(disparos)} disparos, '
          f'giros cortados {cortado * 0.05:.0f} s de {girando_t * 0.05:.0f} s girando')
    for t, wo, wi in disparos[:8]:
        print(f'  t={t:5.1f} s: odom {wo:+.2f} rad/s, IMU {wi:+.2f} rad/s')
    w_od = np.interp(t_imu, odom[:, 0], odom[:, 6])
    sel = np.abs(w_od) > GIRO_MIN
    dif = np.abs(w_od - wz_imu)[sel]
    print(f'girando: |giro odom| mediana {np.median(np.abs(w_od[sel])):.2f}, '
          f'máx {np.abs(w_od[sel]).max():.2f} rad/s; |odom − IMU| mediana {np.median(dif):.2f}, '
          f'p95 {np.percentile(dif, 95):.2f} (umbral {Config().diferencia_patina_rad_s})')

    # --- avance: tramos rectos contra el rayo hacia atrás y hacia adelante ---
    def rango(scan, angulo):
        _, a_min, inc, r, r_max = scan
        k = int(round(dif_angulo(angulo, a_min) / inc)) % len(r)
        v = r[max(0, k - 2):k + 3]
        v = v[np.isfinite(v) & (v > 0.05) & (v < r_max)]
        return float(np.median(v)) if len(v) else float('nan')

    t_scan = np.array([s[0] for s in scans])
    rectos, inicio = [], None
    for k in range(len(odom)):
        moviendo = math.hypot(odom[k, 4], odom[k, 5]) > AVANCE_MIN and abs(odom[k, 6]) < 0.05
        if moviendo and inicio is None:
            inicio = k
        elif not moviendo and inicio is not None:
            if odom[k - 1, 0] - odom[inicio, 0] > 1.0:
                rectos.append((inicio, k - 1))
            inicio = None
    print(f'{len(rectos)} tramos rectos de más de 1 s')
    for i, j in rectos:
        dx, dy = odom[j, 1] - odom[i, 1], odom[j, 2] - odom[i, 2]
        # avance en el marco del robot al inicio del tramo
        c, s = math.cos(odom[i, 3]), math.sin(odom[i, 3])
        adelante, costado = c * dx + s * dy, -s * dx + c * dy
        rumbo = math.atan2(costado, adelante)
        a_scan = scans[int(np.argmin(abs(t_scan - odom[i, 0])))]
        b_scan = scans[int(np.argmin(abs(t_scan - odom[j, 0])))]
        atras = rango(b_scan, rumbo + math.pi) - rango(a_scan, rumbo + math.pi)
        frente = rango(a_scan, rumbo) - rango(b_scan, rumbo)
        d = math.hypot(adelante, costado)
        print(f'  t={odom[i, 0] - t0:5.1f}-{odom[j, 0] - t0:5.1f} s: odom {d:.3f} m '
              f'(rumbo {math.degrees(rumbo):.0f}°) | lidar atrás {atras:+.3f} '
              f'(escala {atras / d:.2f}) adelante {frente:+.3f} (escala {frente / d:.2f})')

    # --- LiDAR ---
    _, a_min, inc, r, r_max = scans[0]
    validos = np.mean([np.mean(np.isfinite(s[3]) & (s[3] > 0)) for s in scans])
    print(f'LiDAR: {len(r)} rayos, {math.degrees(inc):.2f}°/rayo, '
          f'{1 / np.median(np.diff(t_scan)):.1f} Hz, válidos {100 * validos:.0f} %')

    # --- rojo ---
    t_od = odom[:, 0]
    filas, guardadas = [], 0
    paso_fotos = max(1, len(imagenes) // max(1, a.fotos * 4))
    for k, (t, m) in enumerate(imagenes):
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[:, :, :3]
        rgb = img if m.encoding.lower().startswith('rgb') else img[:, :, ::-1]
        blobs = segmentar_rojo(np.ascontiguousarray(rgb), cfg)
        wz = float(odom[int(np.argmin(abs(t_od - t))), 6])
        filas.append((t - t0, len(blobs), max((b.area for b in blobs), default=0), wz))
        if blobs and guardadas < a.fotos and k % paso_fotos == 0:
            dibujo = np.ascontiguousarray(rgb[:, :, ::-1])
            for b in blobs:
                cv2.rectangle(dibujo, (b.u_min, b.v_min), (b.u_max, b.v_max), (0, 255, 0), 1)
            cv2.putText(dibujo, f't={t - t0:.1f} wz={wz:+.2f}', (4, 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
            cv2.imwrite(str(salida / f'rojo_{t - t0:06.1f}.png'), dibujo)
            guardadas += 1
    filas = np.array(filas)
    con = filas[filas[:, 1] > 0]
    girando = np.abs(filas[:, 3]) > GIRO_MIN
    print(f'cámara: {imagenes[0][1].width}×{imagenes[0][1].height} {imagenes[0][1].encoding}, '
          f'{len(filas)} imágenes')
    print(f'rojo: en {len(con)} imágenes ({100 * len(con) / len(filas):.0f} %); '
          f'{int(np.sum(girando & (filas[:, 1] > 0)))} de ellas girando')
    if len(con):
        print(f'área del blob mayor: mediana {np.median(con[:, 2]):.0f} px, '
              f'mín {con[:, 2].min():.0f}, máx {con[:, 2].max():.0f} (area_min_px '
              f'{cfg.area_min_px})')
    # Tramos con rojo, para ubicarlos en el bag.
    tramos, ini = [], None
    for t, n, _, _ in filas:
        if n and ini is None:
            ini = t
        elif not n and ini is not None:
            tramos.append((ini, t))
            ini = None
    print('tramos con rojo: ' + ', '.join(f'{x:.1f}-{y:.1f}' for x, y in tramos if y - x > 0.3))
    print(f'fotos en {salida}/')


if __name__ == '__main__':
    main()
