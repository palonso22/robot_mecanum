#!/usr/bin/env python3
"""Cómo esquivó las cajas una corrida de práctica: dónde se trabó y qué tan cerca pasó.

    python3 practica/analizar_esquive.py build/practica/pasillo_cajas [--mundo ruta.world]

Lee la trayectoria real (trayectoria.jsonl, pose de Gazebo a 1 Hz), las cajas del mundo
(links `cuadrado_*`) y, si están, resultado.json y diagnostico.csv. Imprime, por caja, la
distancia mínima del centro del robot a la caja y si la dejó atrás (en x, para el pasillo),
y cada tramo trabado (menos de 3 cm en 15 s) con la caja más cercana y qué pedía cada uno.
Es una herramienta de práctica: no forma parte del software de competencia.
"""
import argparse
import csv
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

LADO = 0.25


def cajas_del_mundo(ruta):
    cajas = []
    for link in ET.parse(ruta).getroot().iter('link'):
        nombre = link.get('name', '')
        if nombre.startswith('cuadrado_'):
            x, y = (float(v) for v in link.find('pose').text.split()[:2])
            cajas.append((nombre, x, y))
    return cajas


def distancia_a_caja(x, y, cx, cy):
    dx = max(abs(x - cx) - LADO / 2, 0.0)
    dy = max(abs(y - cy) - LADO / 2, 0.0)
    return math.hypot(dx, dy)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('carpeta')
    ap.add_argument('--mundo', default=None)
    a = ap.parse_args()
    carpeta = Path(a.carpeta)
    mundo = a.mundo
    if mundo is None:
        nombre = carpeta.name.split('_')
        for k in range(len(nombre), 0, -1):
            cand = Path(__file__).parent / 'mundos' / ('_'.join(nombre[:k]) + '_victimas.world')
            if cand.exists():
                mundo = cand
                break
    cajas = cajas_del_mundo(mundo)
    tray = [json.loads(lin) for lin in open(carpeta / 'trayectoria.jsonl') if lin.strip()]
    diag = []
    if (carpeta / 'diagnostico.csv').exists():
        diag = list(csv.DictReader(open(carpeta / 'diagnostico.csv')))

    print(f'Corrida {carpeta.name}: {len(tray)} poses, x máxima {max(p["x"] for p in tray):.2f} m')
    if (carpeta / 'resultado.json').exists():
        r = json.load(open(carpeta / 'resultado.json'))
        print(f'  {r.get("resumen")} | fin: {r.get("termino_por")} | '
              f'colisiones: {r["puntaje"].get("penalizacion_colisiones")}')
    print('\nPor caja (centro del robot a la cara más cercana; el robot mide 0.32 × 0.22):')
    for nombre, cx, cy in cajas:
        dmin, tmin = min((distancia_a_caja(p['x'], p['y'], cx, cy), p['t']) for p in tray)
        pasada = next((p['t'] for p in tray if p['x'] > cx + LADO), None)
        estado = f'la pasó a los {pasada:.0f} s' if pasada is not None else 'NO la pasó'
        print(f'  {nombre:16s} ({cx:5.2f}, {cy:5.2f}): mínimo {dmin:.2f} m a los {tmin:.0f} s, '
              f'{estado}')

    print('\nTramos trabado (menos de 3 cm en 15 s):')
    i = 0
    hubo = False
    while i < len(tray):
        j = i
        while j + 1 < len(tray) and math.hypot(tray[j + 1]['x'] - tray[i]['x'],
                                               tray[j + 1]['y'] - tray[i]['y']) < 0.03:
            j += 1
        if tray[j]['t'] - tray[i]['t'] >= 15:
            hubo = True
            x, y = tray[i]['x'], tray[i]['y']
            nombre, cx, cy = min(cajas, key=lambda c: distancia_a_caja(x, y, c[1], c[2]))
            print(f'  {tray[i]["t"]:5.0f}-{tray[j]["t"]:5.0f} s en ({x:.2f}, {y:.2f}): '
                  f'{distancia_a_caja(x, y, cx, cy):.2f} m de {nombre}')
        i = j + 1
    if not hubo:
        print('  ninguno')
    if diag:
        cuentas = {}
        for f in diag:
            if f['mision'] not in ('explorando', 'regresando'):
                continue
            nav = float(f['nav_v'] or 0)
            esc = float(f['escala'] or 1)
            clave = ('nadie manda' if not f['fuente'] else
                     'Nav2 pide ~0' if f['fuente'] == 'nav' and nav < 0.02 else
                     'supervisor frena' if esc < 0.99 else f'{f["fuente"]} mueve')
            cuentas[clave] = cuentas.get(clave, 0) + 1
        total = sum(cuentas.values()) or 1
        print('\nNavegando (diagnóstico): ' + ', '.join(
            f'{k} {100 * v / total:.0f} %' for k, v in sorted(cuentas.items(), key=lambda kv: -kv[1])))


if __name__ == '__main__':
    main()
