#!/usr/bin/env python3
"""Muestra las fotos de costmap que guarda diagnostico.py cuando el robot se traba.

    python3 practica/ver_fotos.py build/practica/<mapa>/fotos.jsonl [--local] [--n 3]

Cada foto es el costmap global (o el local con --local) en 2 × 2 m alrededor del robot:
R = robot (pose estimada), p = plan de Nav2, # letal, i inscripto (el centro del robot ya
choca), + costo alto, - costo bajo, . libre, ? desconocido. Arriba = y mayor.
"""
import argparse
import json


def dibujar(recorte, robot, plan):
    filas = [list(f) for f in recorte['filas']]
    alto, res = len(filas), recorte['res']
    x0, y0 = recorte['esquina']

    def poner(x, y, c):
        j = int((x - x0) / res)
        i = alto - 1 - int((y - y0) / res)
        if 0 <= i < alto and 0 <= j < len(filas[i]):
            filas[i][j] = c
    for x, y in plan or []:
        poner(x, y, 'p')
    if robot:
        poner(robot[0], robot[1], 'R')
    return '\n'.join(''.join(f) for f in filas)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('archivo')
    ap.add_argument('--local', action='store_true', help='el costmap local en vez del global')
    ap.add_argument('--n', type=int, default=0, help='sólo las últimas N fotos')
    a = ap.parse_args()
    fotos = [json.loads(lin) for lin in open(a.archivo) if lin.strip()]
    if a.n:
        fotos = fotos[-a.n:]
    for f in fotos:
        nombre = 'local' if a.local else 'global'
        sup = f.get('supervisor') or {}
        print(f"\n=== t={f['t']} s  misión: {f['mision']}  pose map {f['pose_map']}  "
              f"real {f['real']}  supervisor: {sup.get('fuente')} hueco {sup.get('hueco_m')}")
        if nombre not in f:
            print(f'(sin costmap {nombre})')
            continue
        robot = f['pose_odom'] if a.local else f['pose_map']
        plan = None if a.local else f.get('plan')    # el plan está en map; el local, en odom
        print(dibujar(f[nombre], robot, plan))


if __name__ == '__main__':
    main()
