# Informe fase 6: calibración del modelo RTK con las grabaciones del 2026-12-22

Fecha: 2026-12-22.

## 1. Datos

Cuatro grabaciones del Summit XL con el ZED-F9P recibiendo correcciones NTRIP, que se activan y desactivan a
propósito (bags en `/mnt/disco/ClaudeData`, 1–4 GB cada uno, casi todo LiDAR):

| bag | qué se hizo | duración | dónde (marco del mundo) |
|---|---|---|---|
| `summit_20261222_121547` | parado; se pone el NTRIP y luego se quita | 221 s | (56, 21), zona abierta al este del edificio 3 |
| `summit_20261222_122155` | vuelta: empieza lejos al este, cruza el edificio 3 y sale por la puerta este | 261 s, 327 m | de (127, −22) a (57, 54) |
| `summit_20261222_123022` | parado junto a la fachada norte; se quita el NTRIP | 74 s | (2, 73) |
| `summit_20261222_123248` | parado cerca de la puerta este; se pone el NTRIP | 162 s | (15, 52) |

- **Correcciones:** estación **MAD1** de la red ERGNSS (punto de montaje `MAD13M`, id 1015) a **17,9 km** al
  noreste. MSM5 de GPS, GLONASS, Galileo y BeiDou a 1 Hz, y 1006/1008/1013/1033/1230 cada 10 s.
- **El receptor solo usa GPS y GLONASS**, como manda `rover.yaml`. Galileo y BeiDou de la base no se usan.
- **Por fin hay NAV-SAT** (cada ~20 s), además de NAV-PVT, NAV-RELPOSNED, NAV-COV, NAV-STATUS, RXM-RTCM y GGA.
- **Extracción:** `gnss_sim_tools.extract_rtk` guarda lo necesario en `data/urjc/rtk/rtk_<bag>.npz` (0,8 MB en
  total; `make extract_rtk` lo regenera desde los bags).

**Verdad:**
- **Bags parados:** la media de las épocas en fix (repetibilidad de 1–2 cm).
- **El bag 123248** nunca fija: su verdad es la localización de sus barridos LiDAR contra el mapa del campus (ICP,
  encaje 0,9, dispersión de 4 mm; §5). Sus posiciones float derivan 5 m.
- **La vuelta:** velocidad de las ruedas y giróscopo integrado, ajustados a los dos tramos en fix (orientación
  inicial, sesgo del giróscopo y escala). Cierra con 0,27 m rms en los anclajes y 0,37 m de residuo en el segundo,
  así que entre medias la verdad vale aproximadamente ±1 m. La odometría de ruedas sola no sirve (el Summit es
  skid-steer), y la orientación de la IMU tampoco, porque usa el magnetómetro y dentro del edificio se desvía.

## 2. Qué hace el receptor real

| comportamiento | medido | caso |
|---|---|---|
| Primera corrección → primera época DGNSS | 2,6 s y 2,55 s (el 1006 llega en el primer lote) | 121547, 123248 |
| DGNSS → float | 1 s y 0 s | 121547, 123248 |
| Float → fix | **41 s** parado en abierto; **28 s** al salir del edificio | 121547, 122155 |
| Sin fix con pocas portadoras | **115 s en float sin fijar** con 8–10 satélites con corrección de fase | 123248 |
| Fix mantenido con pocas portadoras | sí, con 10 | 123022 |
| Fix al cortar el NTRIP | **se mantiene hasta que las correcciones tienen 60 s** (59,6 s; en el otro caso, los 40 s que quedaban de grabación) | 121547, 123022 |
| Error del fix sin correcciones | ≤ 3–6 cm; hAcc crece de 1,4 cm a 5,6 cm (0,7–1,8 mm/s) | 121547, 123022 |
| Al caducar las correcciones | **directo a SPP**, sin pasar por float ni DGNSS. El error crece suavemente, de 3 cm hasta el sesgo SPP (~1,2 m), con τ ≈ 12–15 s | 121547 |
| Float en abierto | horizontal 0,1–0,4 m (mediana 0,21 m) desde la primera época; **vertical de 2,4 m a 0,6 m en ~40 s** | 121547 |
| Float junto a la entrada | **deriva 5 m** en 115 s con hAcc de 0,3–0,6 m (muy optimista) | 123248 |
| Fix | repetibilidad 1–2 cm; hAcc 1,4 cm | todos |
| Correcciones dentro del edificio | **siguen llegando** (edad ≤ 3 s): el enlace del robot no se corta en interior | 122155 |
| Interior | DGNSS y float que se alternan, con errores de 25–55 m y hAcc de 10–17 m (15 satélites usados) | 122155 |

## 3. Cambios en el modelo

En `gnss_sim_core/rtk.py` y `receiver_emulator.py`. Valores por defecto en `gnss_sim_core/config.py`.

| parámetro | antes | ahora | por qué |
|---|---|---|---|
| `corrections_startup_s` (nuevo) | — (DGNSS en la primera época) | 2,5 s desde la llegada de la primera corrección | 2,6 y 2,55 s medidos |
| `time_to_float_s` | 2 s | 1 s | 0–1 s medidos |
| `fixed_hold_s` | 10 s, luego float | **60 s** (= `max_correction_age_s`) | el fix se mantiene hasta que caducan |
| `hold_sigma_rate_m_s` (nuevo) | — | 1 mm/s de edad | crecimiento de hAcc y del error medidos |
| `min_sats_fix` / `min_sats_fix_hold` (nuevo) | 6 para fijar y mantener | **11 para fijar**, 6 para mantener | sin fix con 8–10 en 115 s, fix con 14; mantenido con 10 |
| `time_to_fix_s`, `time_to_fix_spread` (nuevo) | 10 s, fijo | 12 s y dispersión log-normal 0,25 | float → fix de 41 y 28 s a 17,9 km (el modelo da 33,5 s nominales) |
| Error en float | σ que decae de 1 m a 0,3 m + 5 ppm, independiente del entorno | **error de la solución de código ponderado** por w(t) = 0,2 + 0,8·e^(−t/30 s), más 0,1 m + 3 ppm | vertical de 2,4 a 0,6 m en 40 s; deriva de metros junto a edificios |
| `release_tau_s` (nuevo) | la salida saltaba de la posición RTK a la del filtro | relajación con τ = 12 s | τ ≈ 12–15 s medido |
| `config/urjc.yaml` | base genérica a 600 m, internet sin cobertura en interior | **MAD1** (ARP de su 1006), `indoor_outage: false` | la configuración real del robot |

Siguen siendo supuestos:
- **La dependencia con la distancia** (`fix_time_baseline_km`, `ppm_*`, `max_fix_baseline_km`): solo hay una base.
- **`float_max_age_s`:** no se ha observado un corte durante el float.
- **El fijado erróneo:** no se ha observado ninguno.
- **El error absoluto del fix:** sin una verdad independiente solo se mide la repetibilidad.

## 4. Validación

`python -m gnss_sim_tools.rtk_validation` (`make rtk_validation`) ejecuta el emulador del ZED-F9P (el mismo código
que el nodo ROS `ublox_emulator`) en las posiciones reales y a la misma hora UTC. La base simulada se coloca en el
ARP real de MAD1, y las correcciones llegan en los mismos segundos que en la grabación. Si la grabación empieza ya
en fix, el simulador arranca también en fix. Se usan 5 semillas. Las tablas completas están en
[`phase6_rtk_validation_metrics.md`](phase6_rtk_validation_metrics.md).

Tabla con la georreferencia corregida del §5 (posiciones reales en ITRF; verdad de 123248 por LiDAR):

| métrica | real | simulado (mediana y rango de 5 semillas) |
|---|---|---|
| **121547** (parado, abierto) correcciones → DGNSS / float | 2,6 s / 3,6 s | 2,6 s / 3,6 s |
| **121547** float → fix | 41 s | 30 s (20–35) |
| **121547** fix mantenido tras cortar / estado final | 59,6 s / SPP | 59,6 s / SPP |
| **121547** error H mediano SPP / DGNSS / float / fix | 0,52 / 0,58 / 0,21 / 0,01 m | 0,7 / 0,3 / 0,3 / 0,0 m |
| **122155** (vuelta) fracción SPP / DGNSS / float / fix | 0 / 0,42 / 0,17 / 0,41 | 0 / 0,3 / 0,2 / 0,5 |
| **122155** entrada: pérdida del fix; salida: fix de nuevo | t ≈ 99 s; t = 254 s | t ≈ 108 s; t ≈ 250 s |
| **122155** error H mediano en interior | 22 m (DGNSS 27 m) | 7,5 m (DGNSS 9 m) |
| **123022** (pared) en la posición RTK | fix todo el tiempo, 40 s sin correcciones | DGNSS: la escena pone techo encima (§5) |
| **123022** 1 m al norte (cenit abierto en la escena) | fix, mantenido 39,75 s | fix, mantenido 39,7 s |
| **123248** (entrada) correcciones → DGNSS / float | 2,55 s / 2,55 s | 2,6 s / 3,6 s |
| **123248** fracción float / fix | 0,71 / 0 (nunca fija) | 0,7 / 0 (nunca fija) |
| **123248** error H mediano SPP / float / exterior | 4,5 / 3,4 / 3,9 m | 9,3 / 3,3 / 3,8 m |

- **La secuencia de estados se reproduce** en todos los casos en que la escena es correcta: arranque, float, fix,
  mantenimiento hasta los 60 s, caída a SPP, ausencia de fix junto a la entrada, y pérdida y recuperación del fix
  al cruzar el edificio.
- **Errores en exterior:** el SPP en abierto (0,52 frente a 0,7 m) y el float junto a la entrada (3,4 frente a
  3,3 m) coinciden. El SPP junto a la entrada sale peor en el simulador (9 frente a 4,5 m).
- **El fix llega algo antes que en el real** en el caso abierto: 30 s frente a 41 s. Con solo dos tiempos medidos
  (41 y 28 s) no merece la pena afinarlo más.
- **Interior:** el simulador da unas tres veces menos error que el real (limitación conocida, §7).

![líneas de tiempo](figures/rtk_validation_timelines.png)

![errores](figures/rtk_validation_errors.png)

## 5. Georreferencia del mundo corregida (2026-12-23)

**El problema.** El mundo de Gazebo (`urjc_campus_scan.world`), las escenas, las rutas y las verdades están en el
marco del mapa LiDAR del campus. Ese mapa se georreferenció con un grafo de poses anclado en el SPP de las
grabaciones del 13-nov. Las posiciones RTK de estas grabaciones mostraron que esa georreferencia estaba mal: en la
fachada norte, el robot estaba al aire libre (satélites cenitales a 42–47 dB-Hz) y la escena le ponía techo encima.

**La medida.** `python -m gnss_sim_tools.georef_rtk` localiza contra el mapa LiDAR cada barrido tomado en fix
(ICP punto a plano, semilla en la posición RTK). Lo hace en 34 épocas del bag parado 121547 y 17 de la vuelta
122155, que van de x = 9 a x = 70 por la calle sur, (56, 23) y (57, 56). Después empareja la antena en el mundo
con su posición RTK:
- **Datum:** el RTK sale en el datum de la base (MAD1: ETRS89/ETRF2000), y antes del ajuste se pasa a ITRF2020 en
  la época de la grabación (+0,69 m E, +0,69 m N: `gnss_sim_core/datum.py`). El marco del mundo tiene que ser el de
  las efemérides.
- **Ajuste:** el desfase no es uniforme; crece con la distancia (de (0,3, 3,3) m en x = 70 a (0,3, 2,0) m en
  x = 10). Un giro más una traslación lo explican, con un residuo de **0,22 m rms** (18 lugares). La escala no
  cambia nada (1,0014).

| | antes | ahora |
|---|---|---|
| `(0, 0)` del mundo | 40.283644, −3.821479 | **40.28363402, −3.82147059** (ITRF2020) |
| giro de los ejes respecto a ENU | 0 | **1,3663°** (coordenadas giradas en sentido antihorario) |
| error en el campus | 2–3 m | 0,2 m rms donde hay barridos; ~1 m en el norte del edificio 3 (§5.3) |

### 5.1 Qué se ha cambiado

- **gnss_sim:**
  - `LocalFrame` admite `rotation_deg`, con el acimut verdadero en `frame.az_el` (`frames.py`).
  - `config/urjc.yaml` y `data/urjc/frames.yaml` llevan el origen nuevo; `map2world` no cambia, porque la relación
    mapa–mundo es geométrica.
  - La escena v2 se regenera con la conversión exacta (Catastro ETRS89/UTM → ITRF2020 → mundo con giro;
    `urjc.etrs89_utm_to_world`). El desplazamiento residual contra las paredes del LiDAR baja de (−0,6, +3,2) a
    (+0,4, +1,3) m y el ajuste (chamfer) mejora de 0,46 a **0,40 m**.
  - La base RTK admite `datum: ETRS89`: una estación de red difunde ETRS89 y el rover da su solución RTK/DGNSS en
    ETRS89. Se activa en `urjc.yaml` para MAD1, y en el configurador web para las estaciones del IGN.
- **urjc_campus_world (rama `building-3-scan`):** `spherical_coordinates` de `urjc_campus_scan.world` con el
  origen nuevo y `heading_deg` −1,3663. El signo de gz-sim se ha comprobado con el sensor NavSat: con −1,3663 el
  `/gps/fix` de Gazebo coincide con la conversión del simulador (0,27 m, la palanca de la antena), y con +1,3663 se
  desvía 3,1 m. `make_world.py` lo escribe al regenerar el mundo.
- **inout_sim (rama `campus-scan-world`):** el emulador GNSS antiguo (`gnss:=true`) admite `grid_rotation_deg` y
  `grid_scale` (el mundo está a −1,8975° de la cuadrícula UTM, con escala 0,999546), y lo usa
  `urjc_campus_scan_regions.yaml`. También se actualiza la documentación del banco.

### 5.2 Qué cambia en las validaciones anteriores

La georreferencia no cambia el simulador: con 6 semillas, sus errores son los mismos antes y después (tabla).
Lo que cambia es **el error real de las grabaciones del 13-nov**:

| segmento | simulado (6 semillas), marco antiguo | simulado, marco nuevo | real, marco antiguo | real, marco nuevo |
|---|---|---|---|---|
| abierto | 0,60 m (0,52–0,75) | 0,71 m (0,46–0,78) | 0,83 m | **2,39 m** |
| árboles | 0,72 m | 0,68 m | 0,72 m | **2,35 m** |
| fachadas | 0,85 m | 0,88 m | 1,11 m | **2,36 m** |
| interior | 21 m | 20 m | 23 m | 22 m |

Error horizontal mediano del filtro de navegación, fase 3.

- **Por qué cambia el real:** la verdad del 13-nov y el mapa se anclaron en ese mismo SPP, así que la
  georreferencia antigua absorbía su sesgo. El acuerdo de las fases 1–5 en exterior (0,83 m real frente a 0,87 m
  simulado) era en parte circular. Con la georreferencia independiente, el sesgo medio del SPP real es
  (−1,3, −0,4) m en gi1 (mediana 0,98 m) y (−1,6, +1,5) y (−1,0, +1,5) m en gi2 y gb1 (mediana 2,5 m).
  - Son grabaciones del mismo día y separadas unos minutos, así que es un **sesgo de sesión** de 1–2,5 m.
  - Coincide con el "sesgo de sesión" que aprendía el árbitro INOUT.
  - El 22-dic, con verdad RTK, el SPP real en abierto es de 0,52 m.
- **Por qué no se ajusta ahora:** el simulador no genera ese sesgo; da 0,7 m en ambos días. No lo he ajustado,
  porque con dos días no se puede calibrar una distribución de sesgos de sesión. Hacen falta más grabaciones con
  RTK, al menos una por día distinto.
- **Semillas:** el error simulado de una sola ejecución varía mucho con la semilla (abierto 0,45–1,04 m, interior
  16–27 m), porque los errores del filtro están muy correlados. Las comparaciones de las fases 1–5 con una sola
  semilla hay que leerlas con ese margen. Las tablas de `phase{1,2,3}_metrics.md` se han regenerado con la
  georreferencia nueva, todavía con una semilla.

### 5.3 Lo que no corrige una georreferencia rígida

- **Deformación local del mapa LiDAR.** En el norte del edificio 3 y junto a la puerta este, el mapa está unos
  0,7–1,3 m más al norte de lo que da el ajuste rígido. Lo indican tres cosas: el final de la vuelta (residuo de
  +0,7 m), el Catastro (+1,3 m de desplazamiento residual contra las paredes) y la fachada norte (el cenit abierto
  aparece 1 m al norte de la posición RTK). Corregirlo exige deformar el propio mapa: rehacer el grafo de poses con
  las posiciones RTK como anclajes.
- **Alturas.** El suelo real (RTK − 0,383 m) queda entre −2 y +0,9 m del suelo de la escena según el sitio:
  −0,8 m en (56, 23), de −0,5 a −1,9 m en la calle sur y +0,9 m en la fachada norte. Es el terreno de Gazebo,
  plano alrededor del edificio 3. La altura del origen (730,25 m) no se cambia, porque no hay un desfase común.
- **El marco del mapa de localización no es "UTM menos origen".** Hereda el mismo giro y desfase. Un GNSS real (o
  el simulado con la georreferencia nueva) convertido a ese marco con UTM menos origen queda 2–3 m desplazado del
  mapa LiDAR. Es el caso del robot real, que lo arrastra en INOUT. Las secuencias del banco generadas antes del
  23-dic tienen GNSS coherente con el mapa, pero no con la realidad.

## 6. Reproducir

```bash
make extract_rtk                        # data/urjc/rtk/rtk_<bag>.npz desde /mnt/disco/ClaudeData
python -m gnss_sim_tools.georef_rtk     # georreferencia (necesita los bags y el mapa LiDAR): data/urjc/rtk/georef.yaml
make scene_v2                           # escena v2 con la georreferencia
make rtk_validation                     # §4 (~45 min, 5 semillas)
make validate                           # fases 1-3 con la georreferencia nueva
```

## 7. Limitaciones

- **Muestra pequeña:** cada parámetro calibrado se apoya en uno o dos casos y con una sola base (17,9 km).
- **Interior:** el simulador sigue subestimando el error, con medianas de 9 m frente a 27 m en DGNSS. El receptor
  real usa ~15 satélites débiles dentro y el simulado 4–6 (limitación conocida desde la fase 2).
- **Sesgo de sesión del SPP** (§5.2): no está modelado.
- **NAV-SAT cada ~20 s:** el recuento de portadoras corregidas (`crCorrUsed`) es una muestra, no una serie.
