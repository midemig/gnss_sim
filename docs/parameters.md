# Parámetros calibrables

Estado a 2026-12-15, fases 1 y 2. "Sensibilidad" indica cuánto mueve el parámetro las métricas de validación:
fase 1 con `make sensitivity` ([`phase1_sensitivity.md`](phase1_sensitivity.md)), fase 2 con `make sensitivity2`
([`phase2_sensitivity.md`](phase2_sensitivity.md)). Los valores de la fase 2 se resumen en
[`report_phase2.md`](report_phase2.md), sección 6.

| parámetro | clave de configuración | valor actual | fuente / estado | sensibilidad medida (fase 1) |
|---|---|---|---|---|
| Máscara de navegación | `elevation_mask_deg` | 10° | Medida en los datos: ningún satélite usado por debajo de 10° (también es el valor por defecto de u-blox M8) | Alta en el número de satélites: de 5° a 15° mueve "sim − real usados" en cielo abierto de +0,3 a −3,2 |
| C/N0 nominal por elevación | `receiver.cn0_nominal` | 30 dB-Hz (0°) a 46 dB-Hz (90°) | SUPUESTO genérico; los datos lo confirman (real − nominal en LOS = +0,8 ± 4,6 dB) | Afecta solo al C/N0 (fase 1) y, en la fase 2, al umbral de tracking y a σ |
| Residuo ionosférico tras Klobuchar | `receiver.atmosphere.iono_residual_fraction` | 0,5 | SUPUESTO (Klobuchar corrige ~50 % rms, IS-GPS-200) | Sin efecto en la fase 1 (no hay pseudorangos); fase 2 |
| Residuo troposférico | `receiver.atmosphere.tropo_residual_fraction` | 0,1 | SUPUESTO | Fase 2 |
| Humedad relativa | `receiver.atmosphere.rel_humidity` | 0,5 | SUPUESTO (atmósfera estándar) | ZWD ± 5 cm; despreciable |
| Posición de los árboles | `tree_anchor` (escena) | pose (ortofoto) | El mundo Gazebo no es concluyente | Nula en las métricas (el follaje no atenúa en estos datos) |
| Forma de las copas | `crown_proxy()` | elipsoide ajustado a la malla de cada especie | Derivado del modelo | No medida por separado (los árboles no alteran las métricas) |
| Alturas de edificios (alas del edificio 3, tejado a 8 m) | modelo | 3,5 m / 8 m | Modelo poco preciso | Alta en facade/transition. No hay alternativa con la que medirla (pendiente de alturas reales) |
| Resolución de la caché de rayos | `visibility.cache.*` | 5 cm / 0,05° | Numérica | Nula (por debajo de la resolución del modelo) |
| Atenuación por follaje | `materials.vegetation.attenuation_db_per_m` | 0,51 dB/m | Weissberger (1982), citado en ITU-R P.833, d < 14 m, a 1,575 GHz; datos de noviembre: ~0 dB | Ver la tabla de la fase 2 (0 y 1,5 dB/m) |
| Grosor de muros y losas | `materials.concrete.thickness_m`, `materials.facade.thickness_m` | 0,2 m (10,9 dB por cruce, ITU-R P.2040) | SUPUESTO | Alta en interior y transición (variante con 0,1 m) |
| Fracción de ventana de las fachadas | `materials.facade.window_fraction` | 0 | Desconocida: Catastro no la trae | Alta en interior (variante con 0,3) |
| Permitividad y conductividad | `materials.<m>.itu_p2040` | ITU-R P.2040-3, tabla 3 | Norma | No variada |
| Patrón de antena RHCP | `receiver.antenna.rhcp_gain_db` | +3 dBic en el cénit, −8 dB a 0°, −25 dB en el nadir | SUPUESTO (parche genérico) | No variada |
| Rechazo de LHCP | `receiver.antenna.lhcp_rejection_db` | 12 dB | SUPUESTO | Variante con 6 dB |
| Spacing del correlador | `receiver.dll.spacing_chips` | 1 chip | SUPUESTO (u-blox no lo publica) | Variante con 0,1 chip |
| Ancho de banda del DLL / integración | `receiver.dll.bl_hz`, `t_int_s` | 1 Hz / 20 ms | SUPUESTO | Alta en exterior (variante con 0,25 Hz) |
| Umbral de tracking / navegación | `receiver.tracking_threshold_dbhz`, `navigation_threshold_dbhz` | 10 / 10 dB-Hz | Datos: el percentil 1 del C/N0 seguido es 8 dB-Hz | Variante con 15 dB-Hz |
| Pesos del WLS | `receiver.weighting.model` | cn0 (σ = 1 m a 45 dB-Hz) | Datos: el receptor usa señales de 10–15 dB-Hz y aun así se queda en 1–2 m | Muy alta (variante por elevación) |
| SISRE de las efemérides broadcast | `receiver.sisre_m` | 0,6 m | SUPUESTO (orden de magnitud del SIS URE de GPS) | Baja (ablación) |
| Covarianza reportada | `receiver.covariance` | residuals | Modelo de receptor | Variante UERE de 3 m |
| Reflexiones | `receiver.reflections.*` | on, 150 m, planos de 4 m² o más, sin suelo | Modelo | Variante sin reflexiones |
| **Filtro de navegación (fase 3): todos supuestos** | `receiver.navigation_filter.*` | ver `config/default.yaml` | u-blox no lo publica; se fijarán con el modelo, el firmware y el YAML del driver | [`phase3_sensitivity.md`](phase3_sensitivity.md) |
| Modelo dinámico | `navigation_filter.dynamic_model` (+ `dynamic_models`) | portable (1,0 / 0,5 m/s²) | SUPUESTO (nombre de CFG-NAV5 dynModel; la aceleración asociada también es supuesta) | Baja en exterior (1,0–1,2 m) |
| Suavizado de código | `navigation_filter.code_smoothing.*` | 10 s, enganche a 20 dB-Hz, suelo 0,25 | SUPUESTO (la autocorrelación del error real sugiere un orden de 20 s) | Baja–media |
| Doppler | `navigation_filter.doppler.*` | 0,05 m/s a 45 dB-Hz | SUPUESTO | Muy alta en interior y transiciones |
| Gate de innovación | `navigation_filter.innovation_gate_sigma` | 5σ | SUPUESTO | Alta en colas y covarianza |
| cnoThresh / cnoThreshNumSVs | `navigation_filter.cno_thresh_dbhz`, `cno_thresh_num_svs` | desactivado | Configuración de u-blox | Muy alta en interior |
| Arranque y reinicio | `init_min_svs`, `init_max_hsigma_m`, `reset_after_bad_epochs` | 5 / 10 m / 3 | SUPUESTO | Causa la cola de arranque de gi1 |
| Covarianza reportada | `navigation_filter.reported_covariance` | filter | Modelo de hAcc de u-blox desconocido | Muy alta en NEES (90 / 23 / 18) |
| Máscara de validez | `navigation_filter.pacc_mask_m` | 100 m | u-blox pAcc mask (supuesto) | — |
| **Georreferencia del mundo URJC** | `origin.lat`, `origin.lon`, `origin.rotation_deg` (`config/urjc.yaml`) | 40.28363402, −3.82147059, 1,3663° | MEDIDO (2026-12-23): barridos LiDAR de las grabaciones RTK localizados en el mapa, ITRF2020, residuo 0,22 m rms (`georef_rtk.py`, `report_phase6.md` §5) | Error real frente a verdad; antes 2–3 m |
| Datum de la base RTK | `corrections.base.datum` | ITRF (MAD1: ETRS89) | Las estaciones de red europeas difunden ETRS89 (0,98 m de ITRF en Madrid, 2026) | Salto de ~1 m entre SPP y RTK, como el real |
| **RTK, modelo de comportamiento (fases 4 y 6): CALIBRADO donde se indica, con las grabaciones del 2026-12-22** | `receiver.rtk.*` | ver `gnss_sim_core/config.py` | 4 grabaciones ZED-F9P, NTRIP de MAD1 a 17,9 km | [`report_phase6.md`](report_phase6.md) |
| Edad máxima de las correcciones | `rtk.max_correction_age_s` | 60 s | u-blox CFG-NAVSPG-CONSTR_DGNSSTO; CONFIRMADO: el fix cae a SPP con edad 60 s | Define cuándo se cae a SPP en un corte |
| Arranque de las correcciones | `rtk.corrections_startup_s` | 2,5 s | CALIBRADO: primera corrección → DGNSS en 2,6 y 2,55 s | — |
| Mantener fixed sin correcciones | `rtk.fixed_hold_s`, `hold_sigma_rate_m_s` | 60 s, 1 mm/s | CALIBRADO: fix mantenido 59,6 s (y ≥ 40 s) con error ≤ 6 cm; hAcc crece 0,7–1,8 mm/s | Comportamiento en túneles |
| Mantener float sin correcciones | `rtk.float_max_age_s` | 30 s | SUPUESTO (no observado) | — |
| Tiempo hasta float / fixed | `time_to_float_s`, `time_to_fix_s`, `time_to_fix_spread`, `fix_time_baseline_km` | 1 s / 12 s / 0,25 / 10 km | CALIBRADO a 17,9 km (float 0–1 s tras DGNSS; fix tras 41 y 28 s de float); la dependencia con la distancia sigue SUPUESTA | Primer fix a 17,9 km: ~37 s desde la primera corrección |
| Distancia máxima para fijar | `max_fix_baseline_km` | 35 km | SUPUESTO | Sin fix a 50 km |
| Error en fixed | `sigma_fixed_m`, `ppm_fixed`, `vertical_factor` | 0,01 m + 1 ppm, ×1,5 | Datasheet del ZED-F9P (repetibilidad medida: 1–2 cm; el error absoluto no se puede medir sin una verdad independiente) | — |
| Error en float | `float_code_weight_start`, `float_code_weight_end`, `float_convergence_s`, `sigma_float_floor_m`, `ppm_float` | 1 → 0,2 con 30 s, 0,1 m + 3 ppm | CALIBRADO con un caso abierto (H 0,2 m; V de 2,4 a 0,6 m en 40 s) y uno junto a la entrada (deriva de 5 m) | Float a metros junto a edificios |
| Salida de RTK | `release_tau_s` | 12 s | CALIBRADO: tras caducar, el error crece de 3 cm al sesgo SPP (~1,2 m) con τ 12–15 s | Continuidad de la salida |
| Satélites mínimos (portadora limpia común con la base) | `min_sats_float`, `min_sats_fix`, `min_sats_fix_hold` | 5 / 11 / 6 | CALIBRADO `min_sats_fix` (sin fix con 8–10 en 115 s, fix con 14) y `min_sats_fix_hold` ≤ 10 (fix mantenido con 10); `min_sats_float` SUPUESTO | — |
| Fijado erróneo con NLOS | `p_wrong_fix_per_nlos`, `wrong_fix_offset_m` | 0,1 / 0,25 m | SUPUESTO | Domina el error en fixed de gi1 (25 cm) |
| Decorrelación DGNSS con la distancia | `atmosphere_decorrelation_km`, `orbit_decorrelation_km`, `base_noise_m` | 50 / 2000 km / 0,3 m | SUPUESTO | — |
| Calidad de la base (caster) | `code_sigma_m`, `phase_sigma_m`, `position_error_m`, `rate_hz`, `latency_s`, `drop_probability` | 0,3 m, 3 mm, 0, 1 Hz, 0, 0 | Parámetros del escenario | El error de posición se traslada entero a la solución |
| Enlace por internet | `latency_mean_s`, `latency_jitter_s`, `loss_probability`, `outage_polygons`, `indoor_outage`, `outage_windows` | 0,3 s, 0,1 s, 1 %, —, sí, — | Parámetros del escenario; en `urjc.yaml`, `indoor_outage: false` (MEDIDO: las correcciones del robot llegaron dentro del edificio 3, edad ≤ 3 s) | — |
| Enlace por radio | `freq_mhz`, `tx_power_dbm`, `tx_gain_dbi`, `rx_gain_dbi`, `path_loss_exponent`, `sensitivity_dbm`, `shadowing_db`, `base_antenna_height_m` | 868 MHz, 27 dBm, 2 / 2 dBi, 2,7, −110 dBm, 4 dB, 2 m | Parámetros del módem | Ver los escenarios de radio |
| L2 en el GSV del emulador | `l2_cn0_offset_db` (perfil del emulador) | −4 dB | SUPUESTO | Solo afecta a lo que se ve en el NMEA |
| Residuo ionosférico (ZED-F9P bifrecuencia) | `receiver.atmosphere.iono_residual_fraction` en `config/urjc.yaml` | 0,05 | SUPUESTO: la bifrecuencia elimina el primer orden | Ver la sección 7 de `report_phase4.md` |
| **Atmósfera de la sesión (fase 5)** | `atmosphere.*` | ver `config/default.yaml` | [`report_phase5.md`](report_phase5.md) | — |
| Fuente de la troposfera real | `atmosphere.troposphere.source` | `random` (por defecto) / `open_meteo` (URJC) | Open-Meteo: ERA5 o predicción | URJC: con un 81 % de humedad real, residuo de +8 a +29 cm |
| Climatología del sorteo por sesión | `atmosphere.troposphere.random.*` | σP 8 hPa, T 15 ± 8 °C, HR 0,2–0,95 | SUPUESTO | Varía entre sesiones (`session_seed`) |
| Factor ionosférico de sesión | `atmosphere.ionosphere.scale_mean`, `scale_sigma` | 1,0 / 0,3 (log-normal) | SUPUESTO (Klobuchar corrige ~50 % rms) | Monofrecuencia: alto; bifrecuencia: bajo |
| Mapa ionosférico real | `atmosphere.ionosphere.source: ionex`, `ionex_file` | — | GIM IGS/CODE (CDDIS, con cuenta) | — |
| Ondulación del geoide | `atmosphere.geoid_undulation_m` | 0 / 50,2 (URJC, del GGA) | GGA del receptor | ~1 cm en ZHD |
| Modelo troposférico del receptor | `receiver.atmosphere.troposphere_model`, `rel_humidity` | standard, 0,5 | SUPUESTO | Define el residuo |
| Modelo ionosférico del receptor | `receiver.atmosphere.ionosphere_model`, `dual_frequency_residual_fraction` | klobuchar / dual_frequency (URJC), 0,02 | SUPUESTO para el 2 % | — |
| Error de efemérides por satélite | `ephemeris.truth` | random / precise (URJC) | IGS rapid SP3 + CLK + ANTEX (GPS) | 13-nov: 0,61 m rms real; elimina la dependencia de la semilla |
| **Sesión y correcciones (configurador web)** | `session.*`, `corrections.*` | ver `config/default.yaml` | Parámetros del escenario; los escribe `python -m gnss_sim_tools.webconfig` | — |
| Inicio y duración de la sesión | `session.start_utc`, `session.duration_s` | null (ahora) / 600 s | Escenario. Los nodos ROS arrancan el reloj simulado en `start_utc` | — |
| Efemérides para fechas futuras | `ephemeris.extrapolate_future` (+ `REPEAT_S` en `ephemeris_provider.py`) | sí; periodos de repetición de la traza: GPS 86 154 s, GLONASS 689 248 s, Galileo 861 606 s, BeiDou 603 200 s | SUPUESTO (periodos nominales; GPS de Agnew y Larson 2007). No es una predicción de órbita | Comprobado con efemérides reales a 2 y 20 días: mediana 0,1–0,5°, máximo ~1° en GPS, un GLONASS a 4°; E14 y E18 (órbita excéntrica) salen mal |
| Meteorología sin datos | `atmosphere.troposphere.on_error` | raise (el configurador escribe random) | Open-Meteo solo predice ~16 días | Con `random` se usa el sorteo por sesión |
| Posición de la base | `corrections.base.lat/lon/h`, `placement`, `station`, `world_xy` | 40,2889°, −3,8195°, 735 m (600 m al norte del edificio 3) | Escenario. Estaciones: sourcetable NTRIP del IGN (`data/ign`), redondeadas a 0,01° y sin altura (se usa la del origen de la escena) | El modelo RTK solo usa la longitud de la línea base |
| Modelo de propagación de la radio | `corrections.radio.model` | rays (log_distance sin escena) | SUPUESTO: ninguno de los dos está calibrado (no hay grabación del enlace) | Dos puntos de URJC: a 162 m sin visión directa y 27 dBm, −61,8 dBm (rayos) frente a −67,3 dBm (log-distancia); a 98 m con visión directa y 0 dBm, −70,6 frente a −81,0 dBm |
| Radio por rayos: expansión | — (fijo) | espacio libre, exponente 2 por rayo | SUPUESTO. `path_loss_exponent` solo se usa en `log_distance` | — |
| Radio por rayos: oclusión | `materials.<m>.thickness_m`, `itu_p2040` | pérdida de losa ITU-R P.2040 a la frecuencia de la radio por cada superficie atravesada (hormigón de 0,2 m: 7,4 dB a 868 MHz, 10,9 dB en L1); follaje Weissberger | SUPUESTO el grosor; el terreno no cuenta como obstáculo | Alta detrás de edificios |
| Radio por rayos: reflexión en el suelo | `corrections.radio.rays.ground_reflection`, `polarization`, `default_rover_height_m` | sí, vertical, 1 m | SUPUESTO: suelo plano entre las dos antenas (primera superficie bajo cada una), coeficiente de Fresnel del material, suma coherente con el directo | Muy alta con antenas bajas: más allá de 4·h_b·h_r/λ (23 m con 2 m y 1 m a 868 MHz) la potencia cae con d⁴ |
| Radio por rayos: reflexión en fachadas | `corrections.radio.rays.wall_reflections`, `max_reflection_path_m`, `min_plane_area_m2`, `roughness_loss_db` | sí, 600 m, 4 m², 0 dB | SUPUESTO: un solo rebote especular en planos verticales (método de imágenes), superficie lisa (Fresnel), suma en potencia (fase desconocida: la escena es exacta a decímetros y λ = 0,35 m) | Media: da cobertura tras obstáculos opacos; en URJC domina sobre el directo en el 13 % de las celdas sin visión directa |
| Radio por rayos: lo que no se modela | — | — | SIN difracción (esquinas, tejados), sin dispersión por rugosidad o ventanas, sin rebotes múltiples (cañón urbano), sin diagrama de antena, sin desvanecimiento rápido (queda `shadowing_db` como término aleatorio) | Tras un edificio la cobertura real suele ser mejor que la modelada |

