# Parámetros calibrables

Estado a 2026-12-15, fase 1. "Sensibilidad" indica cuánto mueve el parámetro las métricas de validación de la
fase 1 (`make sensitivity`, [`phase1_sensitivity.md`](phase1_sensitivity.md)). Los parámetros de la fase 2 se
listan con su valor previsto y su fuente; su sensibilidad se medirá en la fase 2.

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
| Atenuación por follaje (fase 2) | `materials.vegetation.attenuation_db_per_m` | ITU-R P.833 (a fijar en la fase 2) | ITU-R P.833 | Datos de noviembre: ~0 dB observados |
| Pérdida por penetración (propuesta para la fase 2) | `materials.<m>.penetration_loss_db` | — | Los datos piden ~27 dB en interior | — |
| Reflectividad por material (fase 2) | `materials.<m>.reflection` | Fresnel / tabla | A documentar | — |
| Ganancia de antena y rechazo de LHCP (fase 2) | `receiver.antenna.*` | — | — | — |
| Spacing del correlador (fase 2) | `receiver.dll.spacing_chips` | 1 / 0,1 | Configuración del receptor | — |
| Umbral de tracking (fase 2) | `receiver.tracking_threshold_dbhz` | ~8–10 dB-Hz | Datos: el percentil 1 del C/N0 seguido es 8 dB-Hz | — |
