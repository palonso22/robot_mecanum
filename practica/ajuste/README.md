# Configuraciones de ajuste (2026-10-28)

Copias completas de `params.yaml` y `nav2.yaml` con unos pocos valores cambiados, para probar sin
tocar los archivos de la entrega. `cfg_X.yaml` reemplaza `params/params.yaml` y `cfg_X_nav2.yaml`
reemplaza `params/nav2.yaml`:

```bash
PARAMS=practica/ajuste/cfg_r5.yaml NAV2=practica/ajuste/cfg_r5_nav2.yaml ETIQUETA=cfg_r5 \
  bash practica/correr_practica.sh laberinto_s2 600 120
```

Con `ODOM_ESCALA=1.22` la odometría se pasa como la del robot real (bag de la semana 10).

## Qué cambia cada una respecto de la configuración actual

| Parámetro | Dónde | Actual | r1 | r2 | r3 | r5 |
|---|---|---|---|---|---|---|
| `vel_lineal_max` | supervisor | 0.30 | 0.40 | 0.48 | 0.40 | 0.40 |
| `vel_lateral_max` | supervisor | 0.20 | 0.25 | 0.30 | 0.25 | 0.25 |
| `vel_angular_max` | supervisor | 1.0 | 1.5 | 1.8 | 1.5 | 1.5 |
| `vencimiento_s` | supervisor | 0.30 | 0.50 | 0.50 | 0.50 | 0.50 |
| `tolerancia_orientacion_rad` | mision | 0.15 | 0.25 | 0.30 | 0.25 | 0.25 |
| `ganancia_giro` | mision | 1.5 | 2.5 | 3.0 | 2.5 | 2.5 |
| `vel_giro_max` | mision | 0.8 | 1.2 | 1.5 | 1.2 | 1.2 |
| `pausa_inspeccion_s` | mision | 1.5 | 1.0 | 0.8 | 1.0 | 1.0 |
| `vel_giro_localizacion` | mision | 0.6 | 0.9 | 1.0 | 0.9 | 0.9 |
| `desired_linear_vel` | nav2 (RPP) | 0.25 | 0.35 | 0.45 | 0.35 | 0.35 |
| `max_lookahead_dist` | nav2 (RPP) | 0.6 | 0.6 | 0.8 | 0.6 | 0.6 |
| `rotate_to_heading_angular_vel` | nav2 (RPP) | 1.0 | 1.5 | 1.8 | 1.5 | 1.5 |
| `rotate_to_heading_min_angle` | nav2 (RPP) | 0.6 | 0.9 | 1.2 | 0.9 | 0.9 |
| `regulated_linear_scaling_min_speed` | nav2 (RPP) | 0.08 | 0.12 | 0.15 | 0.12 | 0.12 |
| `ancho_minimo_creible_m` | mision | 0 | 0 | 0 | 0.20 | 0.20 |
| `no_repetir_tapon` | mision | false | false | false | true | true |
| `reportar_candidatos_lidar` | percepcion | false | false | false | false | true |

Los tres últimos son parámetros nuevos (`maquina_mision.py`, `candidatos.py`); apagados dan el
comportamiento de antes.

- `ancho_minimo_creible_m`: un "hueco" más angosto que esto es el plan (corrido por el error de
  AMCL) pisando una esquina de pared, no un hueco. Sin esto se tapaban huecos de 0.00-0.05 m que
  cerraban el camino a víctimas o a la largada (laberinto_s1 y s2).
- `no_repetir_tapon`: no vuelve a tapar donde ya tapó; en laberinto_s2 se encerró tapando 49 veces.
- `reportar_candidatos_lidar`: un candidato víctima del LiDAR sin caja roja de la cámara que
  coincida se reporta con la posición del LiDAR (en laberinto_s2 y s4 quedó a 5-6 cm de la caja y
  nunca se reportó).

## r6 y omni

- `cfg_r6`: r5 + `liberar_tapones_al_volver: true` (misión, nuevo): si la vuelta falla después de
  todos los intentos y hay tapones puestos, se borran una vez y se reintenta (laberinto_s4: cruzó
  un hueco de 0.35 m a un bolsillo cuya salida había tapado y no pudo volver).
- `cfg_omni`: misión de r6 con giros moderados (`vel_angular_max` 1.0, `ganancia_giro` 1.5,
  `vel_giro_max` 0.8, `vel_giro_localizacion` 0.6, `vel_lateral_max` 0.30) y MPPI con
  `motion_model: Omni` en lugar de RPP (`vx_max` 0.35, `vy_max` 0.30, `wz_max` 0.8, `vx_min` -0.10,
  `PreferForwardCritic` 0.5, `PathAngleCritic.forward_preference` false). Pensada para el robot
  real: corrige de costado en vez de girar en el lugar, y el giro es lo que más se equivoca en la
  odometría real, con ~0.3 s de retardo (`practica/respuesta_bag.py`).
- `cfg_omni_real`: omni con `alpha1`-`alpha5` de AMCL en 0.3; se corre con `ODOM_ESCALA=1.22`.

## r7

- `cfg_r7` / `cfg_r7_nav2`: r6 + lo de `jar/iteracion-2`, todo encendido: `planificar_zonas`
  (explorador: orden de zonas que minimiza el tiempo esperado a las víctimas que faltan),
  `no_rojo_por_pixeles` (percepción: descarta a cualquier distancia si no hay ningún píxel rojo en
  la dirección del candidato) y `alejar_rojo_cortado` (re-mira desde 1,0-1,5 m una caja roja cortada
  por el borde de la imagen). Nav2 igual a `cfg_r6_nav2`. Mismos valores que `cfg_equipo.yaml`.

## r8

- `cfg_r8` / `cfg_r8_nav2`: r7 con los topes del robot real (mail del 31/10: 0,5 m/s en x, 0,5 m/s en
  y y 1 rad/s): `vel_angular_max` 1,5 → 1,0, `vel_giro_max` 1,2 → 1,0 y `rotate_to_heading_angular_vel`
  1,5 → 1,0. Mismos valores que `params/params.yaml` y `params/nav2.yaml`. **Sin validar**:
  `bash validacion/correr_validacion.sh cfg_r8 practica/ajuste/cfg_r8.yaml practica/ajuste/cfg_r8_nav2.yaml completa`.
  `cfg_r7` queda como estaba (1,5 rad/s) para comparar. El parámetro `reportar_candidatos_victima` se
  renombró `reportar_candidatos_lidar` en todas las configs: `verificar_params.py` rechaza nombres con
  "victim" y habría roto el CI.

## r9

`cfg_r9` / `cfg_r9_nav2`: r7 más lo que funcionó en `laberinto_puertas` después de ~25 corridas
(2026-11-02). Se llamó r8 (y antes r8.2) en `feature/mantener_objetivo`; se renombró a r9 porque
`jar/iteracion-2` ya tiene otra `cfg_r8` (r7 con los topes del robot real). Por eso las corridas
de esta versión tienen la etiqueta `cfg_r8_2_*` o `cfg_r8_*`; en `validacion/registro.csv` las
de la batería quedaron como `cfg_r9`.

Cuatro corridas seguidas de 600/600 en `laberinto_puertas` (`laberinto_puertas_cfg_r8_2_prueba3`,
`_2119`, `_2137`, `_2154`: 290, 290, 276 y 250 s); con lo que había antes el mejor fue 400.

Batería (una corrida por mapa, 12 mapas en común con r7): 6450 puntos contra 6400 de r7, igual o
más en todos, 2301 s contra 2659 s, sin víctimas falsas ni roces; `laberinto_puertas` 600.
`maze_3_6x6` no tiene corrida completa. Más lenta que r7 en c9 (+35 s: el mismo punto de
inspección 7 veces, con el candidato ocluido desde ahí) y c13 (+19 s: trabada en el regreso con
RPP "collision ahead" y las recuperaciones del BT fallando).

La clave fue Nav2: el costmap global, con `robot_radius` 0,15 y el error de AMCL (0,10-0,15 m
al principio de la corrida), dejaba 0-6 cm de franja en una puerta de 0,36 m y Nav2 no
planificaba ("no valid path"). Casi todo lo que se probó antes eran parches de eso.

### Qué tiene sobre r7

- **`cfg_r9_nav2`: `robot_radius` 0,12** en el costmap global (antes 0,15; el robot mide 0,11 de
  medio ancho). 0 "no valid path" en las 4 corridas. Las rendijas de ~0,27 m (punta de pared y
  cubo) las sigue tapando la misión al medirlas sobre el plan.
- `paso.vel_m_s` 0,12 (antes 0,08): las maniobras de paso angosto eran la mitad de la corrida.
- `mantener_inspeccion` (explorador): la pose de una inspección se mantiene mientras sirva (en
  r7 saltaba de un lado al otro de la puerta de C).
- `esperar_decision` (misión): al llegar a una inspección se queda mirando hasta que la
  percepción decida, `espera_max_decision_s` 4 s como máximo.
- Dudosos (`seguir_dudosos` en explorador y percepción, `inspecciones.py`): una visita sin votos
  no gasta el intento (hasta `visitas_sin_voto_max`); una con votos sin decidir sí y no repite
  el punto de vista; al terminar la cobertura los no decididos se miran una vez más; un dudoso a
  menos de `dudoso_de_paso_m` del robot se mira de paso; la percepción ofrece los dudosos para
  los cupos que sobren al cierre. `descartes_lejos_max: 1` (todo descarte gasta el intento).
- `descartar_paso_sin_avance` (misión): un paso angosto que "cruza" sin avanzar descarta el goal
  en vez de devolvérselo a Nav2 (se repetía hasta el vigilante).
- `radio_llegada_m` 0,35 (misión): trabado, con Nav2 fallando o con un paso angosto sin avance a
  menos de eso del goal, se lo da por alcanzado (antes se descartaba una inspección a 0,22 m y
  el candidato perdía su último intento).
- `escapar_giro_frenado` (misión): Nav2 pide girar y el supervisor lo frena 2 s con el robot
  quieto: escapa sin soltar el goal. Con `robot_radius` 0,12 Nav2 deja el centro a 0,12 m de una
  esquina y girar necesita ~0,19 (`_2137`: 24 s junto a la caja de B).
- `penalidad_paso_m` 3 m con `despeje_amplio_m` 0,22 (explorador): una pose de inspección a la
  que sólo se llega por un hueco angosto cuesta 3 m más (cruzaba la puerta de A para mirar su
  propia caja). `despeje_inspeccion_m` 0,35: antes valía 0,25 sin querer y una pose quedó en la
  boca de la puerta de D.
- `candidatos.unir_candidatos` (percepción): dos candidatos de la misma caja a menos de 0,25 m
  se unen, salvo que sus votos se contradigan. `candidatos.descarte_por_mayoria`: un rojo falso
  no bloquea el descarte (4 "no rojo" por cada rojo; antes quedó una caja con rojo=1
  no_rojo=29).
- `medir_huecos` (misión, `huecos.py`): mide con el LiDAR los huecos (tramo de rayos lejanos
  entre dos bordes cercanos; el ancho es la menor distancia entre los dos lados; cuantil 0,25 de
  las mediciones, porque de costado mide de más). Pasable con 0,30 m. Sólo los publica en
  `/jar/huecos` (RViz: verde pasable, rojo no) y en el log; el robot no los usa.

### Probado y apagado (en el código, con su flag)

- `max_recuperaciones_nav`: cancelar el goal en la primera recuperación del BT. La limpieza del
  costmap también cuenta como recuperación y es la que destraba: cortó los 12 goals de E en 30 s
  (`laberinto_puertas_cfg_r8_1937`).
- `cruzar_huecos` / `medir_antes_de_descartar`: cruzar por un hueco medido con un plan propio, e
  ir a medir la puerta antes de descartar un goal sin camino. Con Nav2 pasando las puertas no
  hicieron falta, y en `_2119` `cruzar_huecos` eligió una puerta que no había que cruzar (la recta
  del hueco se toma infinita) y el plan recto rozó una caja.
- `descartes_lejos_max` > 1: insistía con poses inalcanzables (`_1721`).
- El BT `navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml`: era para que Nav2
  no fuera y viniera entre dos caminos; no quedó en r9.
- Contra el rojo mal ubicado: `fraccion_rojo_sobre_objeto`, `alto_rojo_min_frac` y
  `candidatos.rojo_requiere_caja`. Cada uno tapa un caso suelto; la punta de pared con V1
  detrás los pasó igual (`_1937`, `_2021`).
- `candidatos.distancia_pared_m` 0,20: menos pedazos de pared como candidatos, pero con poco
  margen para una víctima apoyada en una pared; no probado en la batería.

### Pendientes para r10

1. Dudosos: un candidato `ocluido` desde el punto de inspección no es una visita "sin voto";
   gastar el intento y no repetir ese punto de vista (c9: 7 visitas seguidas, ~50 s). Que mirar
   "de paso" no ponga `sin_voto` en 0.
2. RPP "collision ahead" con el plan del costmap global a 0,12 (c13, regreso): ver si es la
   huella local de 0,32 × 0,22 contra el plan más pegado a la pared.
3. El rojo de una víctima ya conocida, visto detrás de algo más cercano (la punta de la pared
   entre A y B con V1 atrás), no tiene que votar por otro candidato: 3 reportes falsos.
4. Rehacer la ubicación del rojo (transformada completa cámara-LiDAR, ancho del blob contra el
   del objeto) en vez de sumar chequeos.
5. Que el paso angosto arranque sólo cuando Nav2 no puede pasar: ~100 s por corrida en
   maniobras a 0,12 m/s, muchas en puertas que Nav2 ya planifica.
6. `cruzar_huecos`: exigir que el plan de Nav2 (o, sin plan, el desvío) pase por el hueco e ir
   con Nav2 al punto previo antes de la maniobra.
7. Orientarse y esperar la decisión: ~45 s por corrida (costo de giro en el explorador).
8. Métricas en `metricas.py`: tiempo en maniobra, giro por goal, inspecciones por candidato.
9. El regreso fallido de `pasillo_cajas` (r7).

## Otras

- `cfg_amcl` / `cfg_amcl_nav2`: la configuración actual con `alpha1`-`alpha5` de AMCL en 0.3 (en
  vez de 0.1), para la odometría del robot real.
- `dwb.yaml`, `navfn.yaml`, `dwb_navfn.yaml`: sólo Nav2 (`NAV2=`), para comparar contra el guiado
  y el planificador anteriores: DWB en lugar de RPP, NavFn en lugar de Smac 2D, o los dos.

Resultados: página "Robot JAR 2026 por dentro", sección "Cómo anda".
