#!/usr/bin/env python3
"""Genera el escenario de práctica `laberinto_puertas`: habitaciones con un hueco angosto en la puerta.

    python3 practica/mundos/generar_puertas.py

Repite muchas veces lo que costaba tiempo en laberinto_s4: un hueco de 0.36 a 0.45 m entre una
caja y la pared, que el robot tiene que cruzar con la maniobra de paso angosto para entrar a una
zona y otra vez para salir. Como en la competencia, las cajas están en el mundo pero NO en el
mapa.

Celdas de 1 m como en generar_laberintos.py (6 × 5, bordes en x = -0.5..5.5, y = -0.5..4.5);
el robot larga en (0, 0). Vista desde arriba:

    y=4  | C       | D       | E       |
    y=3  | C       | D       | E       |      C, E: con víctima; D: con un distractor
         +--[c1]---+--[c2]---+------[c5]-    puertas con caja en y = 2.5
    y=2  | pasillo central, de punta a punta |
         +   +[c1]-----------+--[c4]------    puertas con caja en y = 1.5
    y=1  | ↑ | A        A    | B       B |
    y=0  | L | A        A    =  B       B |    A–B unidas por una puerta ancha (=), sin caja
          x=0  1        2        3   4   5

- 5 puertas, cada una con una caja que deja un hueco angosto de un lado (0.36 a 0.44 m: la
  maniobra de paso angosto, entre ancho_imposible_m 0.34 y ancho_min_hueco_m 0.45) y uno
  que no pasa (0.15 a 0.23 m) del otro.
- 3 víctimas (A, C y E), a más de 1 m entre sí, y distractores no rojos en B y D: el
  explorador tiene que entrar igual a las 5 habitaciones para verlas.
- A y B se comunican por una puerta ancha: B se puede recorrer entrando por A y saliendo por
  su propia puerta, en vez de cruzar dos veces la misma.
"""
import math
from pathlib import Path

from escenario import LADO_CAJA, escribir

AQUI = Path(__file__).resolve().parent
NOMBRE = 'laberinto_puertas'
INTERIOR = 0.9                            # ancho libre de una puerta (celda de 1 m - pared)
GRANDE = 0.35                             # caja gris, como distractor_caja_grande

# Paredes: (nombre, cx, cy, largo_x, ancho_y). Bordes iguales a los de generar_laberintos.py.
PAREDES = [
    ('borde_s', 2.5, -0.5, 6.1, 0.1),
    ('borde_n', 2.5, 4.5, 6.1, 0.1),
    ('borde_o', -0.5, 2.0, 0.1, 5.1),
    ('borde_e', 5.5, 2.0, 0.1, 5.1),
    # Abajo: columna de largada | habitación A | habitación B
    ('largada_a', 0.5, 0.5, 0.1, 2.1),            # x = 0.5, y de -0.5 a 1.5
    ('a_b', 2.5, 1.0, 0.1, 1.1),                  # x = 2.5, y de 0.45 a 1.55: puerta ancha abajo
    ('techo_ab_1', 2.5, 1.5, 2.1, 0.1),           # y = 1.5, x de 1.45 a 3.55
    ('techo_ab_2', 4.975, 1.5, 1.05, 0.1),        # y = 1.5, x de 4.45 a 5.5
    # Arriba: habitaciones C | D | E
    ('piso_c', 0.025, 2.5, 1.05, 0.1),            # y = 2.5, x de -0.5 a 0.55
    ('poste_cd', 1.5, 2.5, 0.1, 0.1),             # entre las puertas de C y D
    ('piso_de', 3.5, 2.5, 2.1, 0.1),              # y = 2.5, x de 2.45 a 4.55
    ('c_d', 1.5, 3.5, 0.1, 2.1),                  # x = 1.5, y de 2.5 a 4.5
    ('d_e', 3.5, 3.5, 0.1, 2.1),                  # x = 3.5, y de 2.5 a 4.5
]

# Puertas: (habitación, x izquierda de la abertura, y de la pared, hueco angosto, lado de la
# caja, color, lado del hueco angosto). La caja va centrada en la línea de la pared.
PUERTAS = [
    ('a', 0.55, 1.5, 0.42, LADO_CAJA, 'azul', 'izquierda'),
    ('b', 3.55, 1.5, 0.38, GRANDE, 'gris', 'derecha'),
    ('c', 0.55, 2.5, 0.44, LADO_CAJA, 'azul', 'derecha'),
    ('d', 1.55, 2.5, 0.40, GRANDE, 'gris', 'izquierda'),
    ('e', 4.55, 2.5, 0.36, GRANDE, 'gris', 'izquierda'),
]


def caja_en_puerta(x0, hueco, lado, del_lado):
    """Centro en x de la caja que deja `hueco` libre del lado pedido de la abertura."""
    if del_lado == 'izquierda':
        return x0 + hueco + lado / 2
    return x0 + INTERIOR - hueco - lado / 2


def cajas():
    marcas = []
    for k, (hab, x0, y, hueco, lado, color, lado_hueco) in enumerate(PUERTAS, 1):
        cx = caja_en_puerta(x0, hueco, lado, lado_hueco)
        nombre = f'cuadrado_azul_{k}' if color == 'azul' else f'distractor_puerta_{hab}'
        marcas.append((nombre, round(cx, 4), y, 'caja', lado, color))
    return marcas + [
        ('cuadrado_rojo_1', 1.6, 0.2),                                  # A
        ('cuadrado_rojo_2', 0.3, 3.8),                                  # C
        ('cuadrado_rojo_3', 4.7, 3.8),                                  # E
        ('distractor_cilindro', 4.2, 0.6, 'cilindro', 0.22, 'verde'),    # B
        ('distractor_caja_d', 2.6, 3.7, 'caja', LADO_CAJA, 'amarillo'),  # D
    ]


def huecos():
    """Huecos de cada puerta, para revisar a mano."""
    for hab, x0, _, hueco, lado, _, lado_hueco in PUERTAS:
        cx = caja_en_puerta(x0, hueco, lado, lado_hueco)
        izq = cx - lado / 2 - x0
        der = x0 + INTERIOR - (cx + lado / 2)
        print(f'puerta {hab}: hueco izquierdo {izq:.3f} m, derecho {der:.3f} m')
    rojas = [(c[1], c[2]) for c in cajas() if 'rojo' in c[0]]
    print('víctimas a', ', '.join(f'{math.dist(p, q):.2f}' for i, p in enumerate(rojas)
                                  for q in rojas[i + 1:]), 'm entre sí')


def main():
    escribir(AQUI, NOMBRE, PAREDES, cajas(), (-0.75, -0.75, 5.75, 4.75),
             lambda x, y: -0.45 < x < 5.45 and -0.45 < y < 4.45)
    huecos()


if __name__ == '__main__':
    main()
