#!/usr/bin/env bash
# Arma la carpeta de la entrega (lo que va al fork) y corre los controles del CI sobre ella.
#
#   bash practica/preparar_entrega.sh [destino]     (por defecto /tmp/entrega_jar)
#
# La entrega no lleva mapas ni mundos de Gazebo (reglamento §10; tools/verificar_estructura.py los
# rechaza), así que practica/ y validacion/ se quedan afuera. Va: src/, tools/, equipo.yaml,
# requirements.txt, README.md, LICENSE y .gitignore. Copiar el resultado al fork.
set -o pipefail

RAIZ="$(cd "$(dirname "$0")/.." && pwd)"
DESTINO="${1:-/tmp/entrega_jar}"
rm -rf "$DESTINO" && mkdir -p "$DESTINO"
for f in src tools equipo.yaml requirements.txt README.md LICENSE .gitignore; do
  [[ -e "$RAIZ/$f" ]] && cp -r "$RAIZ/$f" "$DESTINO/"
done
find "$DESTINO" -name __pycache__ -prune -exec rm -rf {} +
echo "entrega armada en $DESTINO"
cd "$DESTINO" && bash tools/verificar.sh
