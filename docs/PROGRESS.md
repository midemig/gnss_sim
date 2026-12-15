# Avances, instrucciones y estado

## Estado (2026-12-15)

- [x] Fase 1: geometría de satélites, visibilidad y atmósfera. Informe en [`report_phase1.md`](report_phase1.md).
- [ ] **CHECKPOINT: revisión de la fase 1 por Miguel Ángel** antes de empezar la fase 2. El informe termina con
      las preguntas abiertas.
- [ ] Fase 2: reflexiones de un rebote, NLOS, multipath (DLL), vegetación, receptor WLS, NavSatFix, bag de
      salida.

## Decisiones tomadas (con el usuario)

1. **Frames.** El GT se pasa al frame del mundo Gazebo con `old2new` y luego `map2world_xy` (transformación
   conocida, congelada en `data/urjc/frames.yaml`). Los rayos se lanzan en ese frame. La transformación
   mapa→ENU se estima aparte con Umeyama y RANSAC y se compara con la nominal.
2. **Altura de la antena:** suelo del modelo bajo la antena más 0,383 m (palanca de `/tf_static`).
3. **Secuencias:** se valida con gi1, gi2 y gb1. El modelo del edificio no es preciso y no hay alturas reales.
4. **Repositorio:** privado, con todo dentro, incluido este fichero.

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
make validate          # tests + ejemplo sintético + validación fase 1 (~80 s); figuras en docs/figures
make sensitivity       # requiere ~/inout_ws/src/urjc_campus_world (variantes de escena)
make extract           # regenerar data/urjc/*_gnss.npz desde ~/bagfiles (los bags no están en el repo)
make scene             # regenerar data/urjc/urjc_scene.npz desde el mundo Gazebo
make ros               # colcon build del paquete ROS 2 (Rolling) en ~/gnss_sim_ws
```

El nodo ROS necesita el core y las dependencias de pip en el PYTHONPATH (ver README).

## Datos en el repositorio (`data/`)

| fichero | qué | de dónde |
|---|---|---|
| `rinex/BRDC00IGS_R_20263170000_01D_MN.rnx.gz` | efemérides broadcast multi-GNSS del 2026-11-13 | IGS vía BKG (`igs.bkg.bund.de/root_ftp/IGS/BRDC/2026/317/`) |
| `sp3/IGS0OPSRAP_20263170000_01D_15M_ORB.SP3.gz` | órbita rapid IGS (solo GPS), para el test | `igs.bkg.bund.de/root_ftp/IGS/products/2444/` |
| `urjc/{gi1,gi2,gb1}_gnss.npz` | NAV-PVT, NavSatFix, NAV-COV, NMEA, palanca de antena y primer scan | `make extract` desde `~/bagfiles/gps_inout_*` |
| `urjc/frames.yaml` | `old2new` y `map2world` congelados | `urjc_campus_world/tools/building_3_scan/common.py` |
| `urjc/urjc_scene.npz` | escena del mundo `urjc_campus_scan.world` (311 596 triángulos, float32) | `make scene` |

## Pendientes y notas

- El receptor no graba RXM-RAWX ni NAV-SAT. Para próximas grabaciones conviene activarlos (pseudorangos y
  flags por satélite).
- El mundo `urjc_campus_scan` y sus modelos del edificio 3 **no están subidos** en `urjc_campus_world`.
  `data/urjc/urjc_scene.npz` es la copia que hace reproducible esta validación.
