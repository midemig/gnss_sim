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
- **El bag 123248** nunca fija: se usa la mediana del float, con unos 0,5 m de incertidumbre. Por eso sus errores
  son orientativos.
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

| métrica | real | simulado (mediana y rango de 5 semillas) |
|---|---|---|
| **121547** (parado, abierto) correcciones → DGNSS / float | 2,6 s / 3,6 s | 2,6 s / 3,6 s |
| **121547** float → fix | 41 s | 30 s (20–35) |
| **121547** fix mantenido tras cortar / estado final | 59,6 s / SPP | 59,6 s / SPP |
| **121547** error H mediano SPP / DGNSS / float / fix | 1,07 / 0,58 / 0,21 / 0,01 m | 0,8 / 0,4 / 0,4 / 0,0 m |
| **122155** (vuelta) fracción SPP / DGNSS / float / fix | 0 / 0,42 / 0,17 / 0,41 | 0 / 0,4 / 0,2 / 0,4 |
| **122155** entrada: pérdida del fix; salida: fix de nuevo | t ≈ 99 s; t = 254 s | t ≈ 108 s; t ≈ 250 s |
| **122155** error H mediano en interior | 22 m (DGNSS 27 m) | 12 m (DGNSS 12 m) |
| **123022** (pared) en la posición RTK | fix todo el tiempo, 40 s sin correcciones | DGNSS: la escena pone techo encima (§5) |
| **123022** 3,5 m al norte (cenit abierto en la escena) | fix, mantenido 39,75 s | fix, mantenido 39,7 s |
| **123248** (entrada) correcciones → DGNSS / float | 2,55 s / 2,55 s | 2,6 s / 3,6 s |
| **123248** fracción float / fix | 0,71 / 0 (nunca fija) | 0,7 / 0 (nunca fija) |
| **123248** error H mediano float | 1,0 m (verdad ±0,5 m) | 0,8 m |

- **La secuencia de estados se reproduce** en todos los casos en que la escena es correcta: arranque, float, fix,
  mantenimiento hasta los 60 s, caída a SPP, ausencia de fix junto a la entrada, y pérdida y recuperación del fix
  al cruzar el edificio.
- **El fix llega algo antes que en el real** en el caso abierto: 30 s frente a 41 s. Con solo dos tiempos medidos
  (41 y 28 s) no merece la pena afinarlo más.
- **El float en abierto sale el doble de malo** (0,4 frente a 0,21 m): el peso del error de código es algo alto
  para cielo abierto. Junto a la entrada acierta.
- **Interior:** el simulador sigue dando la mitad de error que el real (limitación conocida, §6).

![líneas de tiempo](figures/rtk_validation_timelines.png)

![errores](figures/rtk_validation_errors.png)

## 5. Hallazgos sobre la escena (con alturas y posiciones RTK)

Son las primeras posiciones con precisión de centímetros en el campus. Revelan dos errores de la escena que
afectan a toda la simulación, no solo al RTK:

1. **Alturas.** La antena real queda 0,75 m por debajo de lo que da la escena (suelo de la escena + 0,383 m) en
   (56, 21), y 0,93 m por encima en (2, 73). El terreno del mundo tiene errores de ±1 m, y en (56, 21) la antena
   real quedaría bajo el suelo de la escena. La validación coloca la antena sobre el suelo de la escena, no a su
   altura RTK.
2. **Fachada norte del edificio 3.** En el bag 123022 el robot estaba al aire libre: los satélites cenitales llegan
   a 42–47 dB-Hz y solo los del sur están atenuados por la pared. Sin embargo, **las dos escenas** (la v1, sacada
   del LiDAR, y la v2, del Catastro) tienen techo hasta 2,75–3 m al norte de esa posición RTK. Cuadra con el error
   de unos 4 m al norte de la verdad antigua alrededor del edificio 3: el mundo se georreferenció con ella. En la
   posición RTK el simulador ve todos los satélites a través del techo y no puede fijar. Por eso el caso se ejecuta
   también 3,5 m al norte, en el primer punto con cenit abierto.
   - **Comprobaciones no concluyentes:** el emparejado de un barrido LiDAR con la escena (orientación ambigua) y el
     paso de la vuelta por puertas y pasillo. Ninguna de las dos fija el desplazamiento.
   - **Propuesta:** re-georreferenciar el mundo con estas grabaciones. Habría que localizar con el LiDAR los bags
     RTK contra el mapa del escaneo y comparar con las posiciones en fix.

## 6. Limitaciones

- **Muestra pequeña:** cada parámetro calibrado se apoya en uno o dos casos y con una sola base (17,9 km).
- **Interior:** el simulador sigue subestimando el error, con medianas de 12 m frente a 27 m en DGNSS. El receptor
  real usa ~15 satélites débiles dentro y el simulado 4–6 (limitación conocida desde la fase 2).
- **Verdad de 123248:** sin fix no hay verdad; sus errores dependen de la mediana del float.
- **NAV-SAT cada ~20 s:** el recuento de portadoras corregidas (`crCorrUsed`) es una muestra, no una serie.
