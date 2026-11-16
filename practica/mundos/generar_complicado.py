#!/usr/bin/env python3
"""Genera `laberinto_complicado`: un laberinto grande, con 4 víctimas y muchos distractores.

    python3 practica/mundos/generar_complicado.py [--semilla 1] [--columnas 8 --filas 6]
    practica/correr_practica.sh laberinto_complicado

Lo más difícil que permite el reglamento, con la misma grilla de 1 m que generar_laberintos.py:

- 8 × 6 celdas (48 m², el doble de maze_1_6x5), con pocos ciclos (8 % de paredes de más
  sacadas) y dos habitaciones abiertas de 2 × 2: ahí los objetos quedan en espacio abierto y
  se ven desde varios lados, no sólo de frente por el pasillo.
- 4 víctimas (cajas rojas de 0.25 m) en celdas a 2 o más celdas entre sí (más de 1 m,
  §6.1), de preferencia en callejones sin salida: hay que entrar hasta el fondo para verlas.
- 10 distractores grandes, ninguno rojo (§6.3): cubos azules del tamaño de una víctima,
  cilindros amarillos y verdes, cajas grises más grandes y un cubo verde. Varios en celdas
  vecinas de una víctima: hay que distinguirlos de cerca.
- 4 distractores chicos pegados a las paredes (los de generar_laberintos.py --chicos): dos
  más bajos que el LiDAR, que sólo ve la cámara, y dos finos.
- Un tercio de los objetos deja un paso angosto de 0.40 a 0.48 m (la maniobra de paso
  angosto); el resto, un paso ancho.
- Cada semilla se valida: con paredes y objetos engordados por el radio del robot, desde la
  largada se llega a todas las víctimas. Si no, se prueba la semilla siguiente.

Las cajas no van al mapa, como en la competencia.
"""
import argparse
import random
from collections import deque
from pathlib import Path

from escenario import LADO_CAJA, escribir
from generar_laberintos import (CELDA, GROSOR, INTERIOR, generar_grilla, paredes_de,
                                ubicar_chicos)

AQUI = Path(__file__).resolve().parent
NOMBRE = 'laberinto_complicado'
VICTIMAS = 4
# (nombre, forma, lado, color). Ninguno rojo (§6.3).
DISTRACTORES = [
    ('cuadrado_azul_1', 'caja', LADO_CAJA, 'azul'),
    ('cuadrado_azul_2', 'caja', LADO_CAJA, 'azul'),
    ('cuadrado_azul_3', 'caja', LADO_CAJA, 'azul'),
    ('distractor_cubo_verde', 'caja', LADO_CAJA, 'verde'),
    ('distractor_cilindro_1', 'cilindro', 0.22, 'amarillo'),
    ('distractor_cilindro_2', 'cilindro', 0.22, 'verde'),
    ('distractor_cilindro_3', 'cilindro', 0.25, 'amarillo'),
    ('distractor_caja_grande_1', 'caja', 0.35, 'gris'),
    ('distractor_caja_grande_2', 'caja', 0.35, 'gris'),
    ('distractor_caja_azul_grande', 'caja', 0.30, 'azul'),
]
RADIO_ROBOT = 0.18           # medio ancho del ROSMASTER X3 (~0.36 m) para validar el paso
RES_VALIDACION = 0.02


def abrir_habitaciones(columnas, filas, abiertas, azar, cuantas=2):
    """Saca las paredes internas de bloques de 2 × 2 celdas (sin la de largada)."""
    esquinas = [(c, f) for c in range(columnas - 1) for f in range(filas - 1) if c + f >= 3]
    azar.shuffle(esquinas)
    elegidas = []
    for c, f in esquinas:
        if len(elegidas) == cuantas:
            break
        if any(abs(c - c2) < 3 and abs(f - f2) < 3 for c2, f2 in elegidas):
            continue                       # que no se peguen: dos salas, no una grande
        elegidas.append((c, f))
        celdas = [(c, f), (c + 1, f), (c, f + 1), (c + 1, f + 1)]
        for a in celdas:
            for b in celdas:
                if a < b and abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1:
                    abiertas.add(frozenset((a, b)))
    return {(c + dc, f + df) for c, f in elegidas for dc in (0, 1) for df in (0, 1)}


def vecinos_abiertos(c, f, abiertas):
    return [v for v in ((c + 1, f), (c - 1, f), (c, f + 1), (c, f - 1))
            if frozenset(((c, f), v)) in abiertas]


def elegir_celdas(columnas, filas, abiertas, salas, azar):
    """Celdas de víctimas (separadas, de preferencia callejones) y de distractores."""
    candidatas = [(c, f) for c in range(columnas) for f in range(filas) if c + f >= 2]
    callejones = [x for x in candidatas
                  if len(vecinos_abiertos(*x, abiertas)) == 1 and x not in salas]
    azar.shuffle(callejones)
    resto = [x for x in candidatas if x not in callejones]
    azar.shuffle(resto)
    victimas = []
    for celda in callejones + resto:
        if len(victimas) == VICTIMAS:
            break
        if all(max(abs(celda[0] - o[0]), abs(celda[1] - o[1])) >= 2 for o in victimas):
            victimas.append(celda)
    if len(victimas) < VICTIMAS:
        return None
    # Distractores: primero celdas vecinas de víctimas (para confundir), después cualquiera.
    libres = [x for x in candidatas if x not in victimas]
    vecinas = [x for x in libres
               if any(abs(x[0] - v[0]) + abs(x[1] - v[1]) == 1 for v in victimas)]
    azar.shuffle(vecinas)
    otras = [x for x in libres if x not in vecinas]
    azar.shuffle(otras)
    distractores = vecinas[:4] + otras
    return victimas, distractores[:len(DISTRACTORES)]


def ubicar(celda, forma, lado, color, nombre, n, abiertas, salas, azar):
    """(nombre, cx, cy, forma, lado, color) dentro de la celda, dejando un paso de un lado."""
    c, f = celda
    cx, cy = c * CELDA, f * CELDA
    if celda in salas:                     # espacio abierto: cerca del centro
        return (nombre, round(cx + azar.uniform(-0.15, 0.15), 4),
                round(cy + azar.uniform(-0.15, 0.15), 4), forma, lado, color)
    horizontal = any(frozenset(((c, f), v)) in abiertas for v in ((c + 1, f), (c - 1, f)))
    libre = INTERIOR - lado
    if n % 3 == 0:
        grande = min(azar.uniform(0.40, 0.48), libre)       # paso angosto
    else:
        grande = azar.uniform(min(0.55, libre), libre - 0.02)
    chico = libre - grande
    desplazamiento = (INTERIOR / 2 - chico - lado / 2) * azar.choice((-1, 1))
    if horizontal:
        cy += desplazamiento
        cx += azar.uniform(-0.2, 0.2)
    else:
        cx += desplazamiento
        cy += azar.uniform(-0.2, 0.2)
    return (nombre, round(cx, 4), round(cy, 4), forma, lado, color)


def alcanzables(paredes, cajas, limites, adentro):
    """¿Desde la largada (0, 0) se llega a cada víctima con el robot engordado?"""
    x0, y0, x1, y1 = limites
    r = RES_VALIDACION
    ancho, alto = int((x1 - x0) / r), int((y1 - y0) / r)

    def libre(i, j):
        x, y = x0 + (j + 0.5) * r, y0 + (i + 0.5) * r
        if not adentro(x, y):
            return False
        for _, cx, cy, sx, sy in paredes:
            if abs(x - cx) <= sx / 2 + RADIO_ROBOT and abs(y - cy) <= sy / 2 + RADIO_ROBOT:
                return False
        for c in cajas:
            lado = c[4] if len(c) > 3 else LADO_CAJA
            # Sólo lo que el robot no puede pisar: todo objeto, también los bajos.
            if abs(x - c[1]) <= lado / 2 + RADIO_ROBOT and abs(y - c[2]) <= lado / 2 + RADIO_ROBOT:
                return False
        return True

    celda = lambda x, y: (int((y - y0) / r), int((x - x0) / r))  # noqa: E731
    inicio = celda(0.0, 0.0)
    if not libre(*inicio):
        return False
    visto = {inicio}
    cola = deque([inicio])
    while cola:
        i, j = cola.popleft()
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            v = (i + di, j + dj)
            if 0 <= v[0] < alto and 0 <= v[1] < ancho and v not in visto and libre(*v):
                visto.add(v)
                cola.append(v)
    # Se llega a una víctima si alguna celda a 0.40 m de su centro es alcanzable (para verla).
    for c in cajas:
        if not c[0].startswith('cuadrado_rojo'):
            continue
        ci, cj = celda(c[1], c[2])
        k = int(0.40 / r)
        if not any((ci + di, cj + dj) in visto
                   for di in range(-k, k + 1) for dj in range(-k, k + 1)):
            return False
    return True


def generar(semilla, columnas, filas):
    azar = random.Random(semilla)
    abiertas = generar_grilla(columnas, filas, azar, ciclos=0.08)
    salas = abrir_habitaciones(columnas, filas, abiertas, azar)
    paredes = paredes_de(columnas, filas, abiertas)
    elegidas = elegir_celdas(columnas, filas, abiertas, salas, azar)
    if elegidas is None:
        return None
    celdas_v, celdas_d = elegidas
    objetos = ([(f'cuadrado_rojo_{k + 1}', 'caja', LADO_CAJA, 'rojo') for k in range(VICTIMAS)]
               + DISTRACTORES[:len(celdas_d)])
    cajas = [ubicar(celda, forma, lado, color, nombre, n, abiertas, salas, azar)
             for n, (celda, (nombre, forma, lado, color))
             in enumerate(zip(celdas_v + celdas_d, objetos))]
    cajas += ubicar_chicos(columnas, filas, abiertas, azar, cajas)
    x0, y0 = -CELDA / 2 - 0.25, -CELDA / 2 - 0.25
    limites = (x0, y0, x0 + columnas * CELDA + 0.5, y0 + filas * CELDA + 0.5)
    borde = CELDA / 2 - GROSOR / 2

    def adentro(x, y):
        return (-borde < x < (columnas - 1) * CELDA + borde
                and -borde < y < (filas - 1) * CELDA + borde)
    if not alcanzables(paredes, cajas, limites, adentro):
        return None
    return paredes, cajas, limites, adentro


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--semilla', type=int, default=1)
    ap.add_argument('--columnas', type=int, default=8)
    ap.add_argument('--filas', type=int, default=6)
    ap.add_argument('--nombre', default=NOMBRE)
    a = ap.parse_args()
    for semilla in range(a.semilla, a.semilla + 200):
        resultado = generar(semilla, a.columnas, a.filas)
        if resultado is not None:
            break
        print(f'semilla {semilla}: alguna víctima no se alcanza, pruebo la siguiente')
    else:
        raise SystemExit('ninguna semilla dio un laberinto transitable')
    paredes, cajas, limites, adentro = resultado
    escribir(AQUI, a.nombre, paredes, cajas, limites, adentro)
    rojas = [c for c in cajas if c[0].startswith('cuadrado_rojo')]
    print(f'{a.nombre} (semilla {semilla}, {a.columnas}x{a.filas}): {len(rojas)} víctimas, '
          f'{len(cajas) - len(rojas)} distractores')
    for c in cajas:
        alto = f' alto {c[6]:.2f}' if len(c) > 6 else ''
        print(f'  {c[0]:28s} {c[3]:8s} {c[4]:.2f} m {c[5]:8s} ({c[1]:5.2f}, {c[2]:5.2f}){alto}')


if __name__ == '__main__':
    main()
