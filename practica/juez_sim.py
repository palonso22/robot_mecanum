#!/usr/bin/env python3
"""Corre tools/juez.py, el juez de práctica del template, contando el tiempo con /clock.

    python3 practica/juez_sim.py <los mismos argumentos que tools/juez.py>

Por qué existe (ADR-0010): el juez del template mide la duración, la inmovilidad, el
retardo del mapa y la `t` de los eventos con reloj de pared (`time.monotonic`). En el
simulador, con un RTF bajo, 600 s de pared son bastante menos de 10 min simulados: la
corrida queda corta y el puntaje no es comparable entre máquinas. tools/ es copia sin
modificar del template (ADR-0009), así que en vez de cambiar el juez, este envoltorio:

1. arranca rclpy con `use_sim_time:=true` para todos los nodos del proceso;
2. reemplaza el módulo `time` que ven juez.py y juez_mock.py por uno cuyo `monotonic()`
   es el reloj del nodo juez (tiempo de simulación); el resto de `time` queda igual;
3. si la corrida se corta con Ctrl+C o SIGTERM, deja que el juez cierre igual y escriba
   resultado.json (el juez del template solo atrapa KeyboardInterrupt, y rclpy levanta
   ExternalShutdownException, o RCLError si el cierre cae justo al armar el wait set, así
   que se perdía el resultado).

En el evento, con el robot físico, se usa tools/juez.py tal cual: ahí la pared es el reloj.
Si el template cambia cómo lee la hora (por ejemplo `from time import monotonic`), esto
deja de tener efecto: por eso verifica al arrancar que los dos módulos usan `time`.
"""
import sys
import time
from pathlib import Path

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'tools'))
import juez  # noqa: E402
import juez_mock  # noqa: E402


class RelojDelNodo:
    """Se hace pasar por el módulo `time`: `monotonic()` sale del reloj del nodo juez."""

    def __init__(self):
        self.nodo = None

    def monotonic(self):
        return self.nodo.get_clock().now().nanoseconds * 1e-9

    def __getattr__(self, nombre):
        return getattr(time, nombre)


def main():
    for modulo in (juez, juez_mock):
        if getattr(modulo, 'time', None) is not time:
            sys.exit(f'juez_sim: {modulo.__file__} ya no usa el módulo time: revisar el envoltorio')

    reloj = RelojDelNodo()
    juez.time = juez_mock.time = reloj

    init_original = juez_mock.JuezMock.__init__

    def init_con_reloj(nodo, args):
        reloj.nodo = nodo      # Node.__init__ corre antes de la primera lectura de la hora
        init_original(nodo, args)
    juez_mock.JuezMock.__init__ = init_con_reloj

    rclpy_init = rclpy.init
    rclpy.init = lambda *a, **k: rclpy_init(args=['juez_sim', '--ros-args', '-p', 'use_sim_time:=true'])

    spin_once = rclpy.spin_once

    def spin_once_tolerante(*a, **k):
        try:
            spin_once(*a, **k)
        except (ExternalShutdownException, RCLError):
            # Ctrl+C/SIGTERM: rclpy cerró el contexto (RCLError si fue justo al armar el
            # wait set). rclpy.ok() pasa a False y el juez sale del bucle y cierra.
            pass
    rclpy.spin_once = spin_once_tolerante

    return juez.main()


if __name__ == '__main__':
    sys.exit(main())
