# Avances, instrucciones y estado

## Estado (2026-12-22)

- [x] Fase 1: geometría de satélites, visibilidad y atmósfera. Informe en [`report_phase1.md`](report_phase1.md).
- [x] Revisión de la fase 1. Respuestas: sí a la pérdida por material, sí a ITU-R P.833 por defecto, alturas a
      buscar en fuentes públicas.
- [x] Fase 2: reflexiones de un rebote, NLOS, multipath (DLL), vegetación, penetración, receptor WLS y
      covarianzas, NavSatFix, bag de salida, escena v2 (Catastro + IGN MDSn). Informe en
      [`report_phase2.md`](report_phase2.md).
- [x] Fase 3 (con parámetros supuestos, a la espera del modelo de receptor, el firmware y el YAML del driver):
      filtro de navegación (suavizado de código, Doppler, EKF, gate, reinicio). Informe en
      [`report_phase3.md`](report_phase3.md).
- [x] Fase 4: emulador del ZED-F9P-04B-01 (simpleRTK2B) con el driver real y el launch del robot (summitXL),
      estación base y caster NTRIP, `ntrip_client` del robot, enlaces de corrección (internet y radio) y RTK de
      nivel A. Informe en [`report_phase4.md`](report_phase4.md).
- [x] Fase 5: atmósfera de cada sesión (meteorología real, factor ionosférico, IONEX opcional) frente al modelo
      del receptor, y errores reales de órbita y reloj de GPS a partir de productos precisos. Informe en
      [`report_phase5.md`](report_phase5.md). En exterior se reproduce la mediana real a ±5 cm.
- [x] Validación repetida con la pasarela part30 corregida en la escena v2 (informe de la fase 5, §5): cambios
      pequeños (fachadas 1,05 m, transición 3,44 m, interior 15,8 m).
- [x] El simulador se usa como fuente GNSS del banco de pruebas INOUT (`midemig/inout_sim`, `bench/`). Estado en
      `inout_sim/docs/ESTADO_BANCO_SIMULADO.md`: piloto de 20 secuencias casi completo (falta la seq_074).
- [x] Configurador web previo a la ejecución (`python -m gnss_sim_tools.webconfig`, rama `web-configurator`,
      2026-12-18): fecha, atmósfera, receptor, base RTK (estaciones del IGN, CERCANA3, coordenadas o dentro del
      mundo), enlace NTRIP o radio, vistas previas calculadas por el simulador y YAML con las secciones nuevas
      `session` y `corrections` que leen los nodos. Radio por rayos sobre la escena (`gnss_sim_core/radio.py`:
      oclusión, suelo y un rebote en fachadas; sin calibrar, sin difracción). Fechas futuras con órbitas repetidas.
      Sin verificar en un navegador real (no hay ninguno en la máquina): el JavaScript se prueba con el motor de Qt.
- [x] Nodo `gnss_sim_node` con entrada de odometría (`pose_source: odometry`, p. ej. el ground truth de Gazebo) y
      `seed`; `inout_sim` `campus_summit.launch.py gnss_sim:=true` lo lanza en vivo (2026-12-21).
- [x] Fase 6 (2026-12-22): modelo RTK calibrado con 4 grabaciones del ZED-F9P con NTRIP de MAD1 (17,9 km) activado
      y desactivado. Arranque de las correcciones, fix mantenido hasta que caducan (60 s), más portadoras para fijar
      que para mantener, float ligado al error de código, salida de RTK continua; MAD1 e internet sin corte en
      interior en `urjc.yaml`. Informe en [`report_phase6.md`](report_phase6.md). Hallazgo: el marco del mundo está
      desplazado ~3 m en la fachada norte del edificio 3 y el terreno tiene errores de ±1 m (propuesta:
      re-georreferenciar con las posiciones RTK).
- [x] Georreferencia del mundo corregida con RTK (2026-12-23, informe de la fase 6 §5): el mundo y el mapa LiDAR
      estaban girados 1,37° y desplazados 2–3 m. Origen nuevo con giro en `urjc.yaml`, `frames.yaml`, el mundo de
      Gazebo y el emulador antiguo de `inout_sim`. Escena v2 regenerada. Datum ETRS89 de la base. Consecuencia: el
      error real en exterior del 13-nov es de ~2,4 m (sesgo de sesión), no de 0,8 m; el simulador no lo genera.
- [ ] Pendiente:
  - GNSS en interior: modelo de señal débil o NLOS (el real sigue ~14 satélites a ~15 dB-Hz; el simulado ~4). No
    es por el número de plantas, comprobado;
  - variables propuestas en el informe de la fase 5, §4: interferencia del robot, antena y cuerpo, vegetación por
    fecha y lluvia, obstáculos dinámicos;
  - grabación con RTK (o con dos receptores) para calibrar `receiver.rtk` y validar;
  - firmware y YAML exactos para los supuestos de `navigation_filter`;
  - ventanas en las fachadas;
  - difracción;
  - modelo de hAcc.

## Decisiones tomadas (con el usuario)

1. **Frames.** El GT se pasa al frame del mundo Gazebo con `old2new` y luego `map2world_xy` (transformación
   conocida, congelada en `data/urjc/frames.yaml`). Los rayos se lanzan en ese frame. La transformación
   mapa→ENU se estima aparte con Umeyama y RANSAC y se compara con la nominal.
2. **Altura de la antena:** suelo del modelo bajo la antena más 0,383 m (palanca de `/tf_static`).
3. **Secuencias:** se valida con gi1, gi2 y gb1. El modelo del edificio no es preciso y no hay alturas reales.
4. **Repositorio:** privado, con todo dentro, incluido este fichero.

## Decisiones (2026-12-16)

- **Efemerides por defecto: las de hoy, a la hora que sea**, salvo que se especifiquen otras. Se descargan de
  BKG y se cachean.
- Las validaciones usan `config/urjc_validation.yaml` (con el RINEX del 13-nov).

## Hallazgos de la fase 4

- Receptor: **ZED-F9P bifrecuencia** (L1/L2; GPS + GLONASS + QZSS + SBAS, según `rover.yaml`). En la fase 1 dije
  "solo L1" y era incorrecto.
- El driver del robot (v2.3.0) configura el emulador sin errores. Las constelaciones que pide coinciden con las
  de los bags.
- **Tal como está el robot, las correcciones NTRIP no llegarían al receptor:** el cliente publica
  `/ntrip_client/rtcm` con `mavros_msgs` y el driver escucha `/rtcm` con `rtcm_msgs`. Hay que remapear y fijar
  `rtcm_message_package`.

## Hallazgos de la fase 2

- **Alturas:** Catastro INSPIRE (plantas) más el MDS normalizado del IGN. Edificio 3: cuerpo central 17 m,
  bloque norte 12 m. Las huellas de Catastro están desplazadas (−0,6, +3,2) m respecto a los muros LiDAR; se
  corrige.
- **Exterior:** el error simulado es unas 2 veces el real. El real está filtrado (autocorrelación de 0,95 a
  1 s) y el simulado es blanco.
- **C/N0:** Pearson de 0,41 a 0,74 frente a la fase 1.
- **Interior:** el simulador pierde los satélites (fachadas ciegas) mientras el receptor real los mantiene.
- **Pesos:** por C/N0 por defecto, con la evidencia de que el receptor usa señales de 10–15 dB-Hz.

## Hallazgos de la fase 1 que condicionan la fase 2

- El receptor (u-blox, L1, GPS+GLONASS, SPP) usa en la solución el 94 % de los satélites que el modelo da por
  bloqueados:
  - en interior, a −27 dB respecto al nominal;
  - en exterior, a −12 dB.

  Hace falta modelar la penetración por material y las reflexiones NLOS.
- El follaje no atenúa de forma medible (noviembre).
- El C/N0 nominal supuesto encaja (+0,8 dB).

## Cómo reproducir

```bash
cd ~/gnss_sim_ws && python3 -m venv --system-site-packages .venv && .venv/bin/pip install -r src/gnss_sim/requirements.txt
cd src/gnss_sim
make validate          # tests + ejemplo sintético + validación de las fases 1 y 2 (~5 min); figuras en docs/figures
make sensitivity2      # sensibilidad de la fase 2 (14 variantes en paralelo, ~20 min)
make scene_v2          # escena v2 desde Catastro + IGN (FETCH=--fetch para descargar de nuevo)
make sensitivity       # requiere ~/inout_ws/src/urjc_campus_world (variantes de escena)
make extract           # regenerar data/urjc/*_gnss.npz desde ~/bagfiles (los bags no están en el repo)
make scene             # regenerar data/urjc/urjc_scene.npz desde el mundo Gazebo
make ros               # colcon build del paquete ROS 2 (Rolling) en ~/gnss_sim_ws
make driver_ws         # driver ublox + ntrip_client + robot_bringup del summitXL en Rolling (third_party/setup_driver_ws.sh)
make rtk               # escenarios RTK y enlaces sin ROS (~25 min)
ros2 launch gnss_sim_ros rtk_sim.launch.py config:=... scene:=...   # cadena completa con el driver real
```

El nodo ROS necesita el core y las dependencias de pip en el PYTHONPATH (ver README).

## Datos en el repositorio (`data/`)

| fichero | qué | de dónde |
|---|---|---|
| `rinex/BRDC00IGS_R_20263170000_01D_MN.rnx.gz` | efemérides broadcast multi-GNSS del 2026-11-13 | IGS vía BKG (`igs.bkg.bund.de/root_ftp/IGS/BRDC/2026/317/`) |
| `sp3/IGS0OPSRAP_20263170000_01D_15M_ORB.SP3.gz` | órbita rapid IGS (solo GPS), para el test | `igs.bkg.bund.de/root_ftp/IGS/products/2444/` |
| `urjc/{gi1,gi2,gb1}_gnss.npz` | NAV-PVT, NavSatFix, NAV-COV, NMEA, palanca de antena y primer scan | `make extract` desde `~/bagfiles/gps_inout_*` |
| `urjc/frames.yaml` | `old2new` y `map2world` congelados | `urjc_campus_world/tools/building_3_scan/common.py` |
| `urjc/urjc_scene.npz` | escena v1 del mundo `urjc_campus_scan.world` (311 596 triángulos, float32) | `make scene` |
| `urjc/urjc_scene_v2.npz`, `urjc_scene_v2_ndsmveg.npz` | escena v2 (Catastro + IGN MDSn), con copas Gazebo o vegetación MDSn | `make scene_v2` |
| `urjc/rtk/rtk_<bag>.npz` | RTK de las grabaciones del 2026-12-22: NAV-PVT, NAV-RELPOSNED, NAV-SAT, RXM-RTCM, RTCM recibido, GGA, odometría, IMU | `make extract_rtk` desde `/mnt/disco/ClaudeData` |
| `urjc/sources/` | partes de edificio de Catastro (GML) y MDSn de edificios y vegetación (GeoTIFF) | Catastro INSPIRE WFS, IGN WCS |

## Pendientes y notas

- Desde el 2026-12-22 el receptor graba NAV-SAT (cada ~20 s), pero no RXM-RAWX. Para próximas grabaciones conviene
  NAV-SAT a 1 Hz y RXM-RAWX (pseudorangos y fase por satélite).
- El mundo `urjc_campus_scan` y su generador están en el fork público `midemig/urjc_campus_world`, rama
  `building-3-scan`. Los gemelos de ruta y el launch del Summit están en `midemig/inout_sim`, rama
  `campus-scan-world`. `data/urjc/urjc_scene.npz` sigue siendo la copia que hace reproducible la validación sin
  esos repos.
- Repositorio de este proyecto: `https://github.com/midemig/gnss_sim` (privado).
