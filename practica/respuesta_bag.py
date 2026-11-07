#!/usr/bin/env python3
"""Respuesta del robot real a /cmd_vel: pedido contra /odom (ruedas) y contra la IMU (giro real).

    python3 practica/respuesta_bag.py ~/rosmaster_ws/bags/laberinto_victimas

Complementa a analizar_bag.py: retardo entre el pedido y el giro real, y cuánto del pedido se
cumple en régimen (pedido constante 0,8 s), por sentido. Bag de la semana 10 (2026-10-28): ~0,3 s
de retardo; giro antihorario 0,99 del pedido (odom 1,11), horario 0,88 (odom 0,94); avance:
odom 1,00 del pedido, y el LiDAR dice 0,77-0,83 de lo que dice odom.
"""
import sys

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

lector = SequentialReader()
lector.open(StorageOptions(uri=sys.argv[1], storage_id='sqlite3'), ConverterOptions('cdr', 'cdr'))
tipos = {t.name: get_message(t.type) for t in lector.get_all_topics_and_types()}
lector.set_filter(__import__('rosbag2_py').StorageFilter(topics=['/cmd_vel', '/odom', '/imu/data']))
cmd, odo, imu = [], [], []
while lector.has_next():
    topic, datos, t = lector.read_next()
    m = deserialize_message(datos, tipos[topic])
    t *= 1e-9
    if topic == '/cmd_vel':
        cmd.append((t, m.linear.x, m.linear.y, m.angular.z))
    elif topic == '/odom':
        v = m.twist.twist
        odo.append((t, v.linear.x, v.linear.y, v.angular.z))
    else:
        imu.append((t, -m.angular_velocity.z))   # z del IMU invertido respecto del robot
cmd, odo, imu = (np.array(x) for x in (cmd, odo, imu))
t0 = cmd[0, 0]
print(f'cmd_vel {len(cmd)} a {len(cmd) / (cmd[-1, 0] - cmd[0, 0]):.1f} Hz; '
      f'pedidos: vx máx {np.abs(cmd[:, 1]).max():.2f}, vy máx {np.abs(cmd[:, 2]).max():.2f}, '
      f'wz máx {np.abs(cmd[:, 3]).max():.2f}')

# Pedido vigente en cada instante de odom/IMU (el último cmd anterior).
def pedido(ts, col):
    i = np.searchsorted(cmd[:, 0], ts) - 1
    return np.where(i >= 0, cmd[np.clip(i, 0, None), col], 0.0)

# Retardo: correlación entre wz pedido y giro de la IMU.
ts = imu[:, 0]
w_ped = pedido(ts, 3)
mejor = max(range(0, 60), key=lambda k: np.corrcoef(w_ped[:len(ts) - k], imu[k:, 1])[0, 1])
dt = np.median(np.diff(ts))
print(f'retardo pedido→giro real (IMU): ~{mejor * dt:.2f} s')

# Régimen estable: pedido constante hace >0.6 s.
for nombre, col, real, ok in (('giro wz', 3, 'imu', 0.2), ('avance vx', 1, 'odom', 0.05),
                              ('lateral vy', 2, 'odom', 0.05)):
    filas = []
    serie = imu if real == 'imu' else odo
    for k in range(len(cmd) - 1):
        a, b = cmd[k, 0] + 0.6, cmd[k + 1, 0]
        if b <= a or abs(cmd[k, col]) < ok:
            continue
        sel = (serie[:, 0] >= a) & (serie[:, 0] < b)
        if sel.sum() < 2:
            continue
        r = serie[sel, 1 if real == 'imu' else col].mean()
        o = odo[(odo[:, 0] >= a) & (odo[:, 0] < b), col].mean()
        filas.append((cmd[k, col], r, o))
    if not filas:
        print(f'{nombre}: sin tramos estables'); continue
    f = np.array(filas)
    esc_real = np.median(f[:, 1] / f[:, 0])
    esc_odom = np.median(f[:, 2] / f[:, 0])
    print(f'{nombre}: {len(f)} tramos estables; pedido |mediana| {np.median(np.abs(f[:, 0])):.2f}; '
          f'odom/pedido {esc_odom:.2f}' + (f'; IMU/pedido {esc_real:.2f}' if real == 'imu' else ''))
# Giro: ¿depende del sentido? (motores dispares)
for s, nom in ((1, 'antihorario'), (-1, 'horario')):
    sel = (np.sign(w_ped) == s) & (np.abs(w_ped) > 0.3)
    if sel.sum() > 20:
        print(f'giro {nom}: IMU/pedido mediana {np.median(imu[sel, 1] / w_ped[sel]):.2f} '
              f'({sel.sum()} muestras)')

print('--- régimen: pedido igual durante los últimos 0,8 s ---')
def estable(ts, col, ventana=0.8, tol=0.02):
    out = []
    for t in ts:
        sel = (cmd[:, 0] > t - ventana) & (cmd[:, 0] <= t)
        prev = cmd[cmd[:, 0] <= t - ventana]
        if sel.sum() < 3 or len(prev) == 0:
            out.append(np.nan); continue
        vals = np.r_[cmd[sel, col], prev[-1, col]]
        out.append(vals[-1] if np.ptp(vals) < tol else np.nan)
    return np.array(out)
wi = estable(imu[:, 0], 3)
wo = estable(odo[:, 0], 3)
for s, nom in ((1, 'antihorario'), (-1, 'horario')):
    sel = np.sign(wi) == s
    sel &= np.abs(wi) > 0.3
    if sel.sum():
        r = imu[sel, 1] / wi[sel]
        print(f'giro {nom}: pedido {np.nanmedian(np.abs(wi[sel])):.2f} rad/s | IMU/pedido {np.median(r):.2f} '
              f'(p10 {np.percentile(r, 10):.2f}, p90 {np.percentile(r, 90):.2f}, {sel.sum()} muestras)')
    selo = (np.sign(wo) == s) & (np.abs(wo) > 0.3)
    if selo.sum():
        print(f'   odom/pedido {np.median(odo[selo, 3] / wo[selo]):.2f} ({selo.sum()} muestras)')
for col, nom in ((1, 'avance vx'), (2, 'lateral vy')):
    p = estable(odo[:, 0], col)
    for s, d in ((1, '+'), (-1, '-')):
        sel = (np.sign(p) == s) & (np.abs(p) > 0.05)
        if sel.sum():
            print(f'{nom} {d}: pedido {np.median(np.abs(p[sel])):.2f} m/s | odom/pedido '
                  f'{np.median(odo[sel, col] / p[sel]):.2f} ({sel.sum()} muestras)')
