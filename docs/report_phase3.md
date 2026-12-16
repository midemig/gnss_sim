# Informe fase 3: filtro de navegación del receptor (con parámetros supuestos)

> **Actualización (2026-12-16):** con el perfil del receptor exacto (ZED-F9P bifrecuencia: residuo ionosférico
> del 5 %), el filtro queda en 0,74 / 0,89 / 1,38 m (open / trees / facade) frente a 0,83 / 0,72 / 1,11 m reales.
> Ver [`report_phase4.md`](report_phase4.md), §7, y `phase3_metrics.md`, regenerado. Las tablas de abajo son las
> del perfil anterior.

Fecha: 2026-12-15. Todo se regenera con `make validate` y la sensibilidad con `make sensitivity3`. Las métricas
completas están en [`phase3_metrics.md`](phase3_metrics.md) y [`phase3_sensitivity.md`](phase3_sensitivity.md).

> **Todo lo que no se sabe del receptor es un parámetro.** u-blox no publica su filtro. Los valores por defecto
> son supuestos documentados y están en `receiver.navigation_filter` de `config/default.yaml`. Cuando se
> conozcan el modelo exacto, el firmware y la configuración del driver (CFG-NAV5/NAVX5), se sustituyen sin
> tocar el código.

## 1. Qué se ha añadido (`gnss_sim_core/navfilter.py`)

| elemento | modelo | parámetros (supuestos) |
|---|---|---|
| Suavizado de código (tipo Hatch, ayudado por portadora) | media del error de código por satélite sobre N ≤ τ/dt épocas mientras haya enganche de portadora; la varianza supuesta baja a max(1/N, suelo) | `code_smoothing.time_s` 10 s, `carrier_lock_dbhz` 20, `variance_floor` 0,25 |
| Doppler | (v_sat − v_rx)·ŝ en LOS; en NLOS usa la dirección de llegada del eco; ruido escalado con el C/N0 | `doppler.sigma_mps_at_45` 0,05 m/s |
| EKF | posición y velocidad (aceleración blanca), un sesgo de reloj por constelación y una deriva común | `dynamic_model` (portable, pedestrian, automotive, stationary, con su aceleración), `clock.bias_psd`, `drift_psd` |
| Cribado | gate de innovación por medida; condición de señal mínima al estilo u-blox (cnoThresh, cnoThreshNumSVs) | `innovation_gate_sigma` 5; `cno_thresh_*` desactivado |
| Arranque y reinicio | inicializa con el WLS si hay 5 satélites o más y σ_h ≤ 10 m; reinicia si rechaza más de la mitad de las medidas 3 épocas seguidas | `init_min_svs`, `init_max_hsigma_m`, `reset_after_bad_epochs` |
| Validez y covarianza reportada | el fix se marca inválido si σ_h supera la máscara; la covarianza reportada puede ser la del filtro, la del WLS por residuos o la mayor de las dos | `pacc_mask_m` 100; `reported_covariance` filter / snapshot / max |

El nodo ROS (`~/fix`) y `bag_sim` usan el filtro por defecto. La velocidad de la antena sale de diferencias de
pose (en el nodo) o del GT (en el bag). Tests: el filtro reduce el error frente al WLS instantáneo, sigue la
velocidad, produce error correlado en el tiempo y respeta las tres opciones de covarianza.

## 2. Resultado (gi1 + gi2 + gb1, escena v2)

Error horizontal mediano / p95 [m]:

| segmento | fase 2 (WLS instantáneo) | **fase 3 (filtro)** | real (u-blox) |
|---|---|---|---|
| open | 1,70 / 3,8 | **1,18** / 18,6 | 0,83 / 1,9 |
| trees | 1,79 / 4,2 | **1,22** / 18,7 | 0,72 / 3,2 |
| facade | 2,48 / 8,9 | 2,46 / 18,6 | 1,11 / 7,5 |
| transition | 9,7 / 282 | **2,84** / 23 | 3,98 / 13 |
| indoor (épocas con fix) | 268 / 2075 (fix 26 %) | **15,9** / 42 (fix 83 %) | 23,4 / 41 (fix 100 %) |
| todas: Wasserstein / KS | 62,8 m / 0,29 | **0,99 m / 0,22** | — |

- **Autocorrelación del error este en exterior** (retardos de 1, 5 y 10 s): gi1 real 1,00/0,99/0,99 frente a
  simulado 1,00/0,99/0,97; gb1 real 0,95/0,76/0,58 frente a 0,96/0,60/0,32. El WLS instantáneo daba unos 0,0.
  **El filtro reproduce la dinámica del error del receptor real.**
- **Interior:** el error pasa de cientos de metros a 16 m (real: 23 m) y el fix se mantiene en el 83 % de las
  épocas (real: 100 %). Con el filtro, el comportamiento de "mantener la solución" sale solo.
- **Cola de errores en exterior** (p95 de 18 m): sale casi toda del arranque de gi1. El filtro se inicializa en
  una transición con un fix sesgado unos 25 m que pasa el umbral de σ_h ≤ 10 m, y tarda unos 130 s en
  converger: el gate rechaza parte de las medidas buenas, pero no las suficientes para reiniciar. El receptor
  real también arranca dentro con 14 m de error y converge de forma gradual en unos 80 s, así que el fenómeno
  existe; en la simulación es más brusco. Los parámetros de arranque y reinicio son supuestos y es el punto a
  calibrar cuando conozcamos el receptor.

![gi1](figures/p3_timeseries_gi1.png)

Hay figuras equivalentes para [gi2](figures/p3_timeseries_gi2.png) y [gb1](figures/p3_timeseries_gb1.png).

![CDF](figures/p3_error_cdf.png)

### Covarianza reportada frente al error real

| covarianza reportada (`reported_covariance`) | dentro de 1σ | dentro de 2σ | NEES medio (ideal: 2) |
|---|---|---|---|
| filter (EKF) | 9 % | 23 % | 90 |
| snapshot (WLS por residuos) | 66 % | 76 % | 23 |
| max | 66 % | 76 % | 18 |
| receptor real (NAV-COV) | 67 % | 85 % | 2,9 |

- **La covarianza del EKF es muy optimista** (σ de unos 0,4 m con errores de 1 a 2 m). El filtro trata como
  ruido blanco errores que están correlados en el tiempo: sesgos NLOS, SISRE, residuos atmosféricos y el propio
  suavizado. El receptor real no comete este error, así que su modelo de hAcc es más conservador.
- La opción `snapshot` (que también cambia qué épocas pasan la máscara de validez) se acerca a la fracción del
  receptor real dentro de 1σ.
- **No cambio el valor por defecto**: lo correcto es conocer cómo calcula u-blox su hAcc. Si lo prefieres
  ahora, `reported_covariance: max` es la opción más prudente.

![covarianza](figures/p3_covariance.png)

## 3. Sensibilidad a los parámetros supuestos

| variante | open | facade | transition | fix indoor | indoor | Wasserstein (todas) | KS | dentro de 1σ | NEES |
|---|---|---|---|---|---|---|---|---|---|
| **base** | 1,18 | 2,46 | 2,84 | 83 % | 15,9 | 0,99 | 0,22 | 0,09 | 90 |
| covarianza snapshot | 1,18 | 2,46 | 2,71 | 72 % | 13,9 | 1,26 | 0,21 | 0,66 | 23 |
| covarianza max | 1,18 | 2,46 | 2,71 | 72 % | 13,9 | 1,26 | 0,21 | 0,66 | 18 |
| suavizado de 20 s | 1,19 | 1,92 | 2,98 | 83 % | 15,9 | 1,76 | 0,24 | 0,09 | 44 |
| sin suavizado | 1,06 | 1,53 | 1,85 | 83 % | 11,9 | 3,12 | 0,17 | 0,23 | 14,5 |
| sin Doppler | 1,02 | 1,77 | 5,03 | 83 % | 42,8 | 9,44 | 0,18 | 0,11 | 24 |
| modelo dinámico pedestrian | 1,04 | 1,80 | 2,24 | 83 % | 15,4 | 1,96 | 0,19 | 0,08 | 53 |
| modelo dinámico automotive | 1,06 | 1,73 | 3,33 | 83 % | 14,4 | 2,10 | 0,18 | 0,12 | 27 |
| gate de 3σ | 1,24 | 2,78 | 2,13 | 83 % | 14,4 | 1,57 | 0,28 | 0,11 | 91 |
| sin gate | 1,01 | 1,85 | 4,18 | 83 % | 21,1 | 4,15 | 0,20 | 0,07 | 692 |
| cnoThresh: 4 satélites ≥ 30 dB-Hz | 1,18 | 2,46 | 2,90 | 15 % | 14,0 | 4,72 | 0,18 | 0,26 | 94 |
| spacing de 0,1 chip | 1,11 | 1,61 | 2,55 | 83 % | 6,7 | 4,58 | 0,23 | 0,21 | 19 |
| hormigón de 0,1 m por cruce | 1,02 | 1,58 | 1,61 | 83 % | 4,3 | 5,93 | 0,28 | 0,07 | 24 |

Lectura:

- **Doppler: imprescindible.** Sin él, el error en interior se triplica (43 m) y el Wasserstein se multiplica
  por 10.
- **Gate de innovación:** quitarlo dispara las colas (NEES de 692) y el error en interior. Su valor exacto
  importa menos.
- **Suavizado, modelo dinámico y gate:** mueven la mediana en exterior solo de 1,0 a 1,2 m. Los datos actuales
  no los distinguen, y por eso tiene sentido fijarlos con la configuración real del receptor.
- **cnoThresh:** si el receptor real tuviera ese filtro de señal (4 satélites a 30 dB-Hz o más), perdería el
  fix dentro (15 %). El real no lo pierde, lo que sugiere que esa condición no está activa o es más laxa: es un
  dato útil cuando conozcamos la configuración.
- **Penetración de 0,1 m y spacing de 0,1 chip:** dan errores en interior de 4–7 m, *por debajo* del real
  (23 m). Con el filtro, la escena base (10,9 dB por cruce) es la que queda en el orden de magnitud real. Esto
  matiza la conclusión de la fase 2: con el WLS instantáneo hacía falta una penetración menor; con un receptor
  que filtra, no.

## 4. Pendiente de los datos del receptor

- **Modelo y firmware** (`MON-VER`): tablas de modelos dinámicos, umbrales de C/N0, máscaras de validez,
  suavizado de pseudorango.
- **Driver y su YAML:** `dynModel`, `minElev`, constelaciones, SBAS y frecuencia, que el driver escribe en el
  receptor al arrancar.
- **Grabación con RXM-RAWX y NAV-SAT:** para identificar los pesos y el criterio de exclusión del receptor real
  y su modelo de hAcc, que es lo que queda por explicar de la covarianza.
