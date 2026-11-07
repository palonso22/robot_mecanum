"""Simulación rápida de la exploración por cobertura (ADR-0005), sin ROS ni Gazebo.

Usa el mismo `Grilla.mejor_goal` que el nodo explorador sobre el mapa de práctica.
El robot va de goal en goal por el camino más corto de la grilla gruesa, mirando
hacia donde avanza; al llegar gira al yaw del goal. Mide cobertura contra tiempo
para comparar estrategias en segundos en vez de corridas de 10 minutos.

    python3 practica/simular_cobertura.py --mapa .../maps/maze_1_6x5.yaml [--png salida.png]
"""
import argparse
import math
import os
import random
import sys

import numpy as np
import yaml
from PIL import Image

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'jar_exploracion'))
from jar_exploracion.cobertura import Grilla  # noqa: E402

AZAR = random.Random(1)


def cargar_mapa(ruta_yaml):
    with open(ruta_yaml) as f:
        meta = yaml.safe_load(f)
    img = np.asarray(Image.open(os.path.join(os.path.dirname(ruta_yaml), meta['image'])))
    p = (255 - img.astype(float)) / 255.0                 # probabilidad de ocupado
    datos = np.where(p > meta['occupied_thresh'], 100, np.where(p < meta['free_thresh'], 0, -1))
    datos = np.flipud(datos)                               # fila 0 de la imagen = arriba
    return datos, meta['resolution'], meta['origin'][0], meta['origin'][1]


def camino(g, mascara, x0, y0, x1, y1):
    """Celdas del camino más corto de (x0, y0) a (x1, y1), bajando por la distancia."""
    dist = g.distancia_por_camino(mascara, x0, y0)
    i, j = g.celda(x1, y1)
    if not g.dentro(i, j) or not np.isfinite(dist[i, j]):
        return [(x1, y1)]
    puntos = [(i, j)]
    while dist[i, j] > 0:
        vecinos = [(i + di, j + dj) for di in (-1, 0, 1) for dj in (-1, 0, 1)
                   if (di or dj) and g.dentro(i + di, j + dj)]
        i, j = min(vecinos, key=lambda c: dist[c])
        puntos.append((i, j))
    return [g.centro(i, j) for i, j in reversed(puntos)]


def simular(datos, res, ox, oy, args, **kw_goal):
    alto, ancho = datos.shape
    g = Grilla(datos.ravel(), ancho, alto, res, ox, oy, resolucion_gruesa=0.10)
    x, y, yaw = args.x, args.y, args.yaw
    t, recorrido, saltos = 0.0, 0.0, []
    curva, goals = [(0.0, 0.0)], []
    # Localización: una vuelta en el lugar sin marcar (gira rápido), después mira.
    t += 2 * math.pi / args.giro
    g.marcar_visto(x, y, yaw, args.fov, args.alcance)
    while t < args.tiempo:
        goal = g.mejor_goal(x, y, args.fov, args.alcance, despeje_min=args.despeje,
                            separacion=0.30, **kw_goal)
        if goal is None:
            break
        gx, gy, gyaw, _ = goal
        navegable = g._componente(g.despeje >= args.despeje, x, y)
        pts = camino(g, navegable, x, y, gx, gy)
        largo = 0.0
        for px, py in pts[1:]:
            d = math.hypot(px - x, py - y)
            if d < 1e-6:
                continue
            nuevo = math.atan2(py - y, px - x)
            giro = abs(math.atan2(math.sin(nuevo - yaw), math.cos(nuevo - yaw)))
            t += d / args.vel + (giro / args.giro if giro > 0.6 else 0.0)
            x, y, yaw = px, py, nuevo
            largo += d
            g.marcar_visto(x, y, yaw, args.fov, args.alcance)
            curva.append((t, g.cobertura(args.x, args.y)))
        giro = abs(math.atan2(math.sin(gyaw - yaw), math.cos(gyaw - yaw)))
        t += giro / args.giro + args.pausa
        yaw = gyaw
        if args.ruido:
            # Llegada imperfecta: tolerancia xy de Nav2 y de orientación de la misión.
            r, a = args.ruido * math.sqrt(AZAR.random()), AZAR.uniform(-math.pi, math.pi)
            nx, ny = x + r * math.cos(a), y + r * math.sin(a)
            if g.dentro(*g.celda(nx, ny)) and g.libre[g.celda(nx, ny)]:
                x, y = nx, ny
            yaw += AZAR.uniform(-0.15, 0.15)
        g.marcar_visto(x, y, yaw, args.fov, args.alcance)
        if not args.sin_visitado:
            g.llegada(gx, gy, gyaw, args.fov, args.alcance)   # el aviso de la misión
        curva.append((t, g.cobertura(args.x, args.y)))
        recorrido += largo
        goals.append((gx, gy, largo))
        if largo > args.salto:
            saltos.append(round(largo, 1))
    return g, curva, goals, recorrido, saltos


def despeje_real(datos, res, ox, oy, goals):
    """Distancia de cada goal a la pared más cercana, en el mapa fino."""
    from scipy import ndimage
    dt = ndimage.distance_transform_edt(datos == 0) * res
    return [dt[int((gy - oy) / res), int((gx - ox) / res)] for gx, gy, _ in goals]


def repetidos(goals, radio=0.3):
    """Goals propuestos a menos de `radio` de uno anterior: vueltas al mismo lugar."""
    return sum(1 for k, (x, y, _) in enumerate(goals)
               if any(math.hypot(x - a, y - b) < radio for a, b, _ in goals[:k]))


def resumen(nombre, curva, goals, recorrido, saltos, despejes):
    def t_hasta(f):
        return next((f'{t:5.0f}' for t, c in curva if c >= f), '   --')
    final = curva[-1]
    print(f'{nombre:28s} cob {final[1]:5.1%} en {final[0]:4.0f}s | t80 {t_hasta(0.8)} '
          f't90 {t_hasta(0.9)} t95 {t_hasta(0.95)} | goals {len(goals):2d} '
          f'camino {recorrido:5.1f} m | repetidos {repetidos(goals):2d} | '
          f'saltos>{ARGS.salto} m: {saltos}')


def graficar(g, curva, goals, args, ruta):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, (a, b) = plt.subplots(1, 2, figsize=(13, 5))
    img = np.where(g.ocupado, 0.0, np.where(g.visto, 1.0, 0.6))
    ext = [g.origen[0], g.origen[0] + g.forma[1] * g.res,
           g.origen[1], g.origen[1] + g.forma[0] * g.res]
    a.imshow(img, origin='lower', cmap='gray', extent=ext, vmin=0, vmax=1)
    xs = [args.x] + [p[0] for p in goals]
    ys = [args.y] + [p[1] for p in goals]
    a.plot(xs, ys, '-o', color='tab:blue', ms=3, lw=1)
    for k, (gx, gy, _) in enumerate(goals, 1):
        a.annotate(str(k), (gx, gy), fontsize=7, color='tab:red')
    a.set_title('orden de goals (gris = sin ver)')
    b.plot([t for t, _ in curva], [c for _, c in curva])
    b.set_xlabel('t [s]')
    b.set_ylabel('cobertura')
    b.grid(True)
    fig.tight_layout()
    fig.savefig(ruta, dpi=110)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--mapa', required=True)
    p.add_argument('--x', type=float, default=0.0)
    p.add_argument('--y', type=float, default=0.0)
    p.add_argument('--yaw', type=float, default=0.0)
    p.add_argument('--fov', type=float, default=1.06)
    p.add_argument('--alcance', type=float, default=1.5)
    p.add_argument('--despeje', type=float, default=0.10)
    p.add_argument('--despeje-goal', type=float, default=0.35)
    p.add_argument('--vel', type=float, default=0.18, help='velocidad media en m/s')
    p.add_argument('--giro', type=float, default=0.8, help='velocidad de giro en rad/s')
    p.add_argument('--pausa', type=float, default=1.5, help='s perdidos por goal')
    p.add_argument('--tiempo', type=float, default=600.0)
    p.add_argument('--salto', type=float, default=2.0, help='camino que cuenta como salto')
    p.add_argument('--costo', type=float, default=30.0)
    p.add_argument('--radio-local', type=float, default=1.5)
    p.add_argument('--ganancia-local', type=float, default=10.0)
    p.add_argument('--sin-visitado', action='store_true',
                   help='sin el aviso de la misión al llegar (comportamiento anterior)')
    p.add_argument('--ganancia-minima', type=float, default=15.0)
    p.add_argument('--fraccion-local', type=float, default=0.5)
    p.add_argument('--ruido', type=float, default=0.0,
                   help='m de error al llegar a cada goal (0.15 = tolerancia de Nav2)')
    p.add_argument('--png', default=None)
    global ARGS
    ARGS = p.parse_args()
    datos, res, ox, oy = cargar_mapa(ARGS.mapa)
    g, curva, goals, recorrido, saltos = simular(datos, res, ox, oy, ARGS,
                                                 costo_distancia=ARGS.costo,
                                                 radio_local=ARGS.radio_local,
                                                 ganancia_local=ARGS.ganancia_local,
                                                 despeje_goal=ARGS.despeje_goal,
                                                 ganancia_minima=ARGS.ganancia_minima,
                                                 fraccion_local=ARGS.fraccion_local)
    resumen(f'fraccion_local {ARGS.fraccion_local}',
            curva, goals, recorrido, saltos, despeje_real(datos, res, ox, oy, goals))
    if ARGS.png:
        graficar(g, curva, goals, ARGS, ARGS.png)


if __name__ == '__main__':
    main()
