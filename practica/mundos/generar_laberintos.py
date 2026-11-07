#!/usr/bin/env python3
"""Genera laberintos de práctica aleatorios con cajas, para probar en mapas que no conocemos.

    python3 practica/mundos/generar_laberintos.py [--semillas 1 2 3 4] [--columnas 6 --filas 5]

Por cada semilla escribe `laberinto_s<semilla>` (mundo + mapa) junto a este archivo; se corre
con `practica/correr_practica.sh laberinto_s<semilla>`.

- Grilla de celdas de 1 m (pasillos de 0.9 m), generada con un recorrido aleatorio en
  profundidad y algunas paredes de más sacadas para que haya ciclos (más de un camino).
- El robot larga en (0, 0), centro de la celda de abajo a la izquierda.
- 2 o 3 víctimas (cajas rojas de 0.25 m, como en práctica) y 3 distractores de otras formas,
  colores y tamaños (§6.3: ningún distractor es rojo): un cubo azul, un cilindro amarillo o
  verde y una caja gris más grande. En celdas al azar, nunca en la de largada ni pegadas a
  ella. La mitad queda en un paso angosto de 0.40 a 0.48 m (lo que resuelve la maniobra de
  paso angosto); el resto deja paso ancho.
- Las cajas no van al mapa, como en la competencia.
- Con `--chicos`, además 4 distractores chicos (`CHICOS`) pegados a paredes: dos más bajos que
  el LiDAR (0.181 m: sólo los ve la cámara) y dos finos. Se llaman `laberinto_c<semilla>`
  (`python3 practica/mundos/generar_laberintos.py --chicos --semillas 5 6 7 8`).
"""
import argparse
import math
import random
from pathlib import Path

from escenario import LADO_CAJA, escribir

AQUI = Path(__file__).resolve().parent
CELDA = 1.0
GROSOR = 0.1
INTERIOR = CELDA - GROSOR                 # 0.9 m de pasillo


def generar_grilla(columnas, filas, azar, ciclos=0.15):
    """Paredes abiertas entre celdas: {((c, f), (c2, f2))} con un DFS y algunos ciclos."""
    abiertas = set()
    visitadas = {(0, 0)}
    pila = [(0, 0)]
    while pila:
        c, f = pila[-1]
        vecinos = [(c + dc, f + df) for dc, df in ((1, 0), (-1, 0), (0, 1), (0, -1))
                   if 0 <= c + dc < columnas and 0 <= f + df < filas
                   and (c + dc, f + df) not in visitadas]
        if not vecinos:
            pila.pop()
            continue
        v = azar.choice(vecinos)
        abiertas.add(frozenset(((c, f), v)))
        visitadas.add(v)
        pila.append(v)
    for c in range(columnas):
        for f in range(filas):
            for v in ((c + 1, f), (c, f + 1)):
                if v[0] < columnas and v[1] < filas and azar.random() < ciclos:
                    abiertas.add(frozenset(((c, f), v)))
    return abiertas


def paredes_de(columnas, filas, abiertas):
    """Segmentos de pared (nombre, cx, cy, sx, sy) en metros; la celda (0, 0) centrada en 0."""
    paredes = []
    largo = CELDA + GROSOR
    # Bordes exteriores.
    ancho_total, alto_total = columnas * CELDA, filas * CELDA
    x_min, y_min = -CELDA / 2, -CELDA / 2
    paredes += [('borde_s', x_min + ancho_total / 2, y_min, ancho_total + GROSOR, GROSOR),
                ('borde_n', x_min + ancho_total / 2, y_min + alto_total,
                 ancho_total + GROSOR, GROSOR),
                ('borde_o', x_min, y_min + alto_total / 2, GROSOR, alto_total + GROSOR),
                ('borde_e', x_min + ancho_total, y_min + alto_total / 2,
                 GROSOR, alto_total + GROSOR)]
    k = 0
    for c in range(columnas):
        for f in range(filas):
            if c + 1 < columnas and frozenset(((c, f), (c + 1, f))) not in abiertas:
                paredes.append((f'pared_{k}', c * CELDA + CELDA / 2, f * CELDA, GROSOR, largo))
                k += 1
            if f + 1 < filas and frozenset(((c, f), (c, f + 1))) not in abiertas:
                paredes.append((f'pared_{k}', c * CELDA, f * CELDA + CELDA / 2, largo, GROSOR))
                k += 1
    return paredes


def ubicar_cajas(columnas, filas, abiertas, azar, victimas):
    """Víctimas y distractores (nombre, cx, cy, forma, lado, color) en celdas distintas."""
    libres = [(c, f) for c in range(columnas) for f in range(filas) if c + f >= 2]
    azar.shuffle(libres)
    # Celdas no vecinas (ni en diagonal): víctimas a más de 1 m entre sí (§6.1, un reporte no
    # puede tocar dos) y sin dos objetos tapando el mismo pasillo.
    celdas = []
    for celda in libres:
        if all(max(abs(celda[0] - o[0]), abs(celda[1] - o[1])) >= 2 for o in celdas):
            celdas.append(celda)
    cajas = []
    objetos = ([(f'cuadrado_rojo_{k + 1}', 'caja', LADO_CAJA, 'rojo') for k in range(victimas)]
               + [('cuadrado_azul_1', 'caja', LADO_CAJA, 'azul'),
                  ('distractor_cilindro', 'cilindro', 0.22, azar.choice(('amarillo', 'verde'))),
                  ('distractor_caja_grande', 'caja', 0.35, 'gris')])
    for n, (nombre, forma, lado, color) in enumerate(objetos):
        c, f = celdas[n]
        horizontal = (frozenset(((c, f), (c + 1, f))) in abiertas
                      or frozenset(((c, f), (c - 1, f))) in abiertas)
        # Hueco del lado chico (no pasa) y del lado grande: angosto (0.40-0.48) o ancho.
        libre = INTERIOR - lado
        if n % 2 == 0:
            grande = min(azar.uniform(0.40, 0.48), libre)
        else:
            grande = azar.uniform(min(0.55, libre), libre - 0.02)
        chico = libre - grande
        desplazamiento = (INTERIOR / 2 - chico - lado / 2) * azar.choice((-1, 1))
        cx, cy = c * CELDA, f * CELDA
        if horizontal:      # el pasillo va en x: la caja se corre en y
            cy += desplazamiento
            cx += azar.uniform(-0.2, 0.2)
        else:
            cx += desplazamiento
            cy += azar.uniform(-0.2, 0.2)
        cajas.append((nombre, round(cx, 4), round(cy, 4), forma, lado, color))
    return cajas


# Distractores chicos (--chicos): (nombre, forma, lado, alto, colores posibles). El LiDAR está
# a 0.181 m del piso: los dos bajos no los ve (sólo la cámara), los finos casi no le devuelven
# puntos. Ninguno es rojo (§6.3).
CHICOS = [('distractor_cubo_chico', 'caja', 0.12, 0.12, ('azul', 'verde', 'amarillo')),
          ('distractor_cilindro_bajo', 'cilindro', 0.14, 0.10, ('azul', 'gris', 'amarillo')),
          ('distractor_cilindro_fino', 'cilindro', 0.08, 0.30, ('verde', 'amarillo', 'gris')),
          ('distractor_caja_chica', 'caja', 0.15, 0.20, ('gris', 'azul', 'verde'))]


def ubicar_chicos(columnas, filas, abiertas, azar, cajas, separacion=0.6):
    """Distractores chicos en celdas sin otros objetos, pegados a una pared (0.03-0.12 m) y a
    `separacion` m de todo otro objeto: dejan pasar al robot por el resto del pasillo y dos
    objetos no cierran uno entre ambos. Nunca en la celda de largada ni al lado."""
    ocupadas = {(round(c[1] / CELDA), round(c[2] / CELDA)) for c in cajas}
    libres = [(c, f) for c in range(columnas) for f in range(filas)
              if c + f >= 2 and (c, f) not in ocupadas]
    azar.shuffle(libres)
    puestos = [(c[1], c[2]) for c in cajas]
    chicos = []
    def posicion(c, f, lado):
        horizontal = (frozenset(((c, f), (c + 1, f))) in abiertas
                      or frozenset(((c, f), (c - 1, f))) in abiertas)
        desplazamiento = ((INTERIOR / 2 - lado / 2 - azar.uniform(0.03, 0.12))
                          * azar.choice((-1, 1)))
        a_lo_largo = azar.uniform(-0.3, 0.3)
        if horizontal:      # el pasillo va en x: contra la pared de arriba o de abajo
            return c * CELDA + a_lo_largo, f * CELDA + desplazamiento
        return c * CELDA + desplazamiento, f * CELDA + a_lo_largo

    for nombre, forma, lado, alto, colores in CHICOS:
        lugar = next(((celda, (cx, cy)) for celda in libres
                      for cx, cy in (posicion(*celda, lado) for _ in range(8))
                      if all(math.hypot(cx - x, cy - y) >= separacion for x, y in puestos)),
                     None)
        if lugar is None:
            continue
        celda, (cx, cy) = lugar
        libres.remove(celda)
        puestos.append((cx, cy))
        chicos.append((nombre, round(cx, 4), round(cy, 4), forma, lado, azar.choice(colores),
                       alto))
    return chicos


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--semillas', type=int, nargs='+', default=[1, 2, 3, 4])
    ap.add_argument('--columnas', type=int, default=6)
    ap.add_argument('--filas', type=int, default=5)
    ap.add_argument('--chicos', action='store_true',
                    help='suma 4 distractores chicos (2 más bajos que el LiDAR); '
                         'los mundos se llaman laberinto_c<semilla>')
    a = ap.parse_args()
    for semilla in a.semillas:
        azar = random.Random(semilla)
        abiertas = generar_grilla(a.columnas, a.filas, azar)
        paredes = paredes_de(a.columnas, a.filas, abiertas)
        victimas = azar.choice((2, 3))
        cajas = ubicar_cajas(a.columnas, a.filas, abiertas, azar, victimas)
        if a.chicos:
            cajas += ubicar_chicos(a.columnas, a.filas, abiertas, azar, cajas)
        x0, y0 = -CELDA / 2 - 0.25, -CELDA / 2 - 0.25
        x1, y1 = x0 + a.columnas * CELDA + 0.5, y0 + a.filas * CELDA + 0.5
        borde = CELDA / 2 - GROSOR / 2

        def adentro(x, y):
            return (-borde < x < (a.columnas - 1) * CELDA + borde
                    and -borde < y < (a.filas - 1) * CELDA + borde)
        nombre = f'laberinto_{"c" if a.chicos else "s"}{semilla}'
        escribir(AQUI, nombre, paredes, cajas, (x0, y0, x1, y1), adentro)
        print(f'{nombre}: {victimas} víctimas | ' + ', '.join(
            f'{c[0]} {c[3]} {c[4]:.2f} m {c[5]} en ({c[1]:.2f}, {c[2]:.2f})'
            + (f' alto {c[6]:.2f}' if len(c) > 6 else '') for c in cajas))


if __name__ == '__main__':
    main()
