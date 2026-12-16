# Informe fase 1: geometría de satélites, visibilidad y atmósfera

> **Corrección (2026-12-16):** el receptor es un **ZED-F9P bifrecuencia (L1/L2)**, no "solo L1" como digo abajo:
> el GSV trae los signal ID 1, 5 y 6 de GPS y 1 y 3 de GLONASS. El C/N0 se compara ahora solo en L1. Ver
> [`report_phase4.md`](report_phase4.md), §5 y §7; las métricas de `phase1_metrics.md` están regeneradas.

Fecha: 2026-12-15. Todo lo de este informe se regenera con `make validate`, en unos 80 s y en CPU. Las
tablas completas están en [`phase1_metrics.md`](phase1_metrics.md) y la sensibilidad en
[`phase1_sensitivity.md`](phase1_sensitivity.md).

## 1. Resumen

- El núcleo está implementado y probado con 31 tests (más 4 de herramientas):
  - tiempo con segundos intercalares;
  - lector RINEX 3/4;
  - órbitas broadcast de GPS, Galileo, BeiDou, QZSS y GLONASS;
  - Klobuchar, y Saastamoinen con mapping de Niell;
  - escena con materiales;
  - raycasting (open3d/Embree, más un backend numpy puro);
  - visibilidad LOS / bloqueado / atenuado con longitud de follaje, DOP y mapas en rejilla.
- **Tiempo y efemérides verificados con los propios datos.** El azimut y la elevación simulados coinciden con
  los que emite el receptor en NMEA GSV. El sesgo medio es menor de 0,15° y el máximo es 1,2° en elevación y
  3° en azimut, que corresponde al redondeo a grado entero del GSV.
- **Reloj del robot sincronizado.** El stamp de recepción va **+45 ms** respecto al UTC GNSS de NAV-PVT en
  gi1 y gi2, y **+50 ms** en gb1 (rango de 32 a 56 ms). Es latencia de puerto serie, no desfase de reloj. Se
  usa el tiempo GNSS como referencia.
- **Georreferenciación.** El datum nominal (el frame mapa es UTM 30N menos un origen) es correcto a 0,3 m. El
  ajuste rígido sobre GNSS de cielo abierto da −0,33° y (0,04, −0,30) m, con un residuo rms de 0,88 m frente a
  1,06 m del nominal. Las diferencias están dentro del error del propio SPP, así que uso el nominal.
- **Cielo abierto y árboles: el simulador cuadra.** El número de satélites utilizables (14,5 a 16 simulados
  frente a 15 a 17,7 reales) y el HDOP (0,72 a 0,79 frente a 0,65 a 0,73) son parecidos. El C/N0 de los
  satélites predichos LOS cuadra con la curva nominal supuesta: real menos nominal = **+0,8 ± 4,6 dB**.
- **Hallazgo principal: el modelo binario "bloqueado" no describe al receptor.** De 8844 satélite-época
  predichos bloqueados (elevación ≥ 10°), **el receptor siguió el 98 % y los usó en la solución el 94 %**:
  - en interior, a 15,6 dB-Hz de media, unos 27 dB por debajo del nominal;
  - en exterior, unos 12 dB por debajo, aunque el obstáculo del modelo los tape por 20° o más.

  En interior el receptor nunca pierde el fix 3D. Usa 14 a 16 satélites y comete errores de 15 a 44 m. Esto
  fija la prioridad de la fase 2: atenuación por penetración y señales NLOS reflejadas, en lugar de
  "bloqueado = perdido".
- **Vegetación: no se ve atenuación medible** (real menos nominal = +0,3 dB en los satélites "atenuados").
  Encaja con una grabación de noviembre con abedules y chopos de hoja caduca, y también con copas mal
  colocadas. No he ajustado nada; queda como hipótesis a contrastar en la fase 2.

## 2. Datos de partida

### Bags

Son cuatro bags de 2026-11-13 hacia las 10:19 UTC, en mcap (tres de ellos comprimidos enteros en zstd). Se
validan **gi1** (`gps_inout_1`, 463 s), **gi2** (`gps_inout_2`, 479 s) y **gb1** (`gps_inout_bridge_1`,
219 s). `gps_inout_canyon` queda fuera, como acordamos.

| topic | tipo | Hz | uso |
|---|---|---|---|
| `/gps/fix` | sensor_msgs/NavSatFix | 1 | covarianza diagonal = hAcc² |
| `/gps/navpvt` | ublox_msgs/NavPVT | 1 | UTC, iTOW, solución, hAcc, pDOP, numSV |
| `/navcov` | ublox_msgs/NavCOV | 1 | covarianza NED completa (para el NEES) |
| `/navstatus` | ublox_msgs/NavSTATUS | 1 | fix 3D, sin DGNSS |
| `/nmea` | nmea_msgs/Sentence | ~20 | RMC, GGA, GSA (satélites usados), GPGSV/GLGSV (el, az, C/N0) |
| `/rxmrtcm` | ublox_msgs/RxmRTCM | 0 msgs | sin correcciones |

- **Receptor:** u-blox con el driver ROS `ublox` (KumarRobotics). Es probablemente de la gama M8 de alta
  precisión (tiene TMODE3 y RXM-RTCM), pero lo deduzco, no lo he confirmado.
- **Señales:** solo L1 (signal id 1 en NMEA 4.10), con **GPS + GLONASS**. No hay Galileo ni BeiDou, y QZSS
  está vacío.
- **Tipo de solución:** fix 3D en el 100 % de las épocas, `flags = gnssFixOK` sin `diffSoln` y sin carrier
  phase: **SPP puro, sin RTK**, así que las magnitudes absolutas son comparables con el simulador.
- **Sin observables raw** (ni RXM-RAWX ni NAV-SAT), así que no puedo recalcular una SPP propia con los datos
  reales. Por satélite solo hay el GSV (C/N0, el y az enteros) y el GSA (usado o no).
- **Máscara de navegación:** es exactamente **10°**. Ningún satélite por debajo de 10° aparece como usado,
  aunque se siguen hasta 0°.
- **Antena:** está en (−0,24, 0,095, 0,383) m respecto a `base_footprint` (`/tf_static`).

### Ground truth

- **Origen:** `inout_sim/config/urjc_<seq>_trajectory.txt`, pose de `base_footprint` en el frame mapa, con t
  relativo al stamp del primer scan LiDAR.
- **Versión:** es la anterior a la corrección del 4 de diciembre, unos 4 m al norte junto al edificio 3. Se
  corrige con `old2new()` (afín, 0,05 m rms) y se pasa al frame del mundo Gazebo con `map2world_xy()`.
  Ambas transformaciones están congeladas en `data/urjc/frames.yaml` y salen de
  `urjc_campus_world/tools/building_3_scan/common.py`.
- **Época de medida:** el GT se interpola al UTC de cada NAV-PVT.
- **Altura de la antena:** suelo del modelo bajo la antena más 0,383 m, como acordamos.

### Modelo 3D

Es el mundo `urjc_campus_scan.world`, convertido en escena con `gnss_sim_tools.gazebo_scene`. Está en el
frame del mundo Gazebo: ENU en 40,283644 / −3,821479, girado 0,53° respecto a UTM.

- **Composición** (311 596 triángulos; se usan las mallas *visuales*, porque las de colisión son bandas
  simplificadas):
  - **Edificio 3, bloque norte y cuerpo central:** malla de vóxeles de 0,2 m del escaneo LiDAR, con un tejado
    puesto a 8 m que no se escaneó.
  - **Alas del edificio 3:** el COLLADA `urjc_building_3_south`, con pasillos y muros de solo 3,5 m y sin
    tejado. **No es preciso**, como ya me advertiste: la altura real de las alas es desconocida.
  - **Resto del campus:** modelado a mano (fachadas, ventanas, vidrio, terreno…), con alturas inciertas.
  - **Árboles:** 455 instancias de abedul, chopo y ficus. Sus mallas son "sopas" de hojas sin cerrar, así
    que cada árbol se sustituye por un **elipsoide cerrado** ajustado a la malla de su especie y centrado en
    la pose del mundo (la posición de la ortofoto): abedul r = 1,6 m, semieje vertical 2,95 m; chopo
    r = 1,6 m, 1,9 m; ficus r = 1,1 m, 1,6 m. `tree_anchor: mesh` las coloca donde las dibuja la malla del
    abedul, unos 2,9 m más allá.
  - **Fuera:** mobiliario y trenes, que están lejos de las rutas.
- **Materiales** (reglas sobre los nombres de las mallas): hormigón, vidrio, metal, vegetación y suelo.

![escena](figures/scene_topview.png)

## 3. Implementación

- `gnss_sim_core` (numpy, pyyaml, pymap3d, todos importables en CPython 3.9 o superior):
  - **Tiempo:** POSIX/ROS UTC a tiempo GPS con la tabla de segundos intercalares del IERS (18 s desde 2017).
    El test reproduce el iTOW 469164000 del primer NAV-PVT de gi1 a partir de su UTC.
  - **Efemérides:** lector RINEX 3.0x/4.0x propio.
    - GPS, Galileo (I/NAV E1 con BGD E5b/E1) y QZSS: keplerianas IS-GPS-200 (BeiDou GEO incluido).
    - GLONASS: integración RK4 en PZ-90 con J2 y aceleraciones luni-solares broadcast.
    - Corrección de tiempo de vuelo y rotación de Sagnac.
  - **Atmósfera:** Klobuchar con alfa/beta del propio RINEX, escalado por (f_L1/f)² para GLONASS FDMA.
    Saastamoinen con atmósfera estándar y humedad configurable, con mapping de Niell (1996). El "receptor"
    corrige una fracción configurable; residuo por defecto: 50 % iono y 10 % tropo (supuestos).
  - **Escena y raycasting:** `RayBackend` con `Open3DBackend` (Embree) y `NumpyBackend` (Möller-Trumbore).
    - **Por qué open3d:** tiene wheel para Python 3.14, que es el del servidor; embreex no la tiene. Además da
      el id del triángulo (y con él el material) y la lista de todas las intersecciones, que es lo que da la
      longitud de follaje.
    - La vegetación no detiene el rayo. Se suma la longitud dentro de las copas cerradas por paridad de
      entradas y salidas, eliminando duplicados en aristas compartidas.
  - **Caché:** los satélites se calculan una vez por época y se reutilizan en todas las posiciones de la
    rejilla; a 20 000 km, el error en un campus es menor de 0,001°. Los rayos se memorizan por (celda de 5 cm,
    satélite, bin de dirección de 0,05°).
  - **Nube de puntos:** vóxeles, más una superficie cerrada por clase. Segmentación `ManualLabels`, o la
    heurística `HeightRoughnessSegmenter` (altura sobre el suelo local más dispersión PCA). Sus limitaciones
    están documentadas en el docstring.
- **Rendimiento:** validar 1162 épocas con unos 23 satélites GPS+GLONASS sobre el horizonte (más 288 rayos de
  cielo por época para la segmentación y el diagnóstico de margen) cuesta unos 50 s en CPU. Un mapa de
  rejilla de 100×100 celdas tarda 0,4 s.

## 4. Tests (pytest; `make test`)

| test | resultado |
|---|---|
| GPS broadcast frente a IGS rapid SP3 (todo el día, 32 satélites) | rms < 2,5 m, máx. < 6 m (medido: mediana de máximos 2,3 m, peor 4,0 m) |
| Kepler frente a `gnss_lib_py` (GPS / Galileo) | GPS < 1 mm. Galileo 0,16 m, porque gnss_lib_py usa la μ de GPS: la diferencia está explicada en el test |
| GLONASS: dos efemérides consecutivas integradas al punto medio | mediana 0,8 m, máx. 2,7 m |
| Muro infinito x = 5 | bloquea exactamente los satélites con componente este > 0 (ambos backends) |
| Muro finito de altura H | bloqueado si y solo si d·tan(el)/sin(az) < H |
| Copa esférica | longitud de follaje 2r, r desde dentro, cuerda 2√(r²−b²) |
| Retardo troposférico cenital a nivel del mar | ZHD 2,31 m, ZTD entre 2,3 y 2,6 m |
| Niell | 1 en el cénit, ~10 a 5°, ≈ 1/sin(el) a 30° |
| Klobuchar | 5 ns·F de noche, oblicuidad, escala con la frecuencia |
| DOP | caso cerrado de cénit más 3 satélites a 0° (HDOP = √(4/3)) |
| NMEA | GSV/GSA multi-constelación, SBAS descartado, checksum |
| Umeyama + RANSAC | recupera 1,3° y (2, −1) m con un 10 % de outliers |

Encontré de paso una peculiaridad de `gnss_lib_py` 1.1.1: sella las efemérides RINEX 18 s tarde, porque lee
la época GPST como si fuera UTC. El test lo evita evaluando por toe.

## 5. Validación con gi1, gi2 y gb1

### 5.1 Segmentación del entorno

Cada época se etiqueta con el modelo, en la posición GT de la antena, usando 288 direcciones de cielo con
elevación ≥ 15°:

- **indoor:** el rayo cenital choca con algo opaco;
- **transition:** a ±10 s de un cambio interior/exterior;
- **trees:** más del 10 % del cielo bajo follaje;
- **facade:** más del 10 % del cielo bloqueado;
- **open:** el resto.

| seq | indoor | transition | trees | facade | open |
|---|---|---|---|---|---|
| gi1 | 190 | 40 | 75 | 65 | 94 |
| gi2 | 182 | 40 | 99 | 75 | 82 |
| gb1 | 0 | 61 | 51 | 22 | 86 |

### 5.2 Número de satélites y DOP: simulado frente a real

Georreferencia nominal; medias o medianas por segmento:

| seq / segmento | sim utilizables | real usados | sim HDOP | real HDOP |
|---|---|---|---|---|
| gi1 open | 14,8 | 15,0 | 0,74 | 0,73 |
| gi1 trees | 13,7 | 15,0 | 0,79 | 0,73 |
| gi1 facade | 10,7 | 14,7 | 1,28 | 0,78 |
| gi1 transition | 3,7 | 14,8 | 2,54 | 0,81 |
| gi1 indoor | 0,0 | 14,0 | — | 0,79 |
| gi2 open | 14,5 | 16,3 | 0,77 | 0,72 |
| gi2 facade | 11,9 | 16,3 | 1,15 | 0,89 |
| gi2 indoor | 0,0 | 15,5 | — | 0,75 |
| gb1 open | 15,9 | 17,7 | 0,78 | 0,67 |
| gb1 transition | 6,7 | 16,8 | 1,47 | 0,76 |

En cielo abierto y bajo árboles el modelo y el receptor coinciden, salvo 1 a 2 satélites que el receptor usa
y el modelo tapa. Junto a fachadas, en transiciones y en interior, el receptor sigue usando casi todos.

![serie temporal gi1](figures/timeseries_gi1.png)

(Hay figuras equivalentes para [gi2](figures/timeseries_gi2.png) y [gb1](figures/timeseries_gb1.png).)

### 5.3 Matriz de confusión por satélite

Satélite-épocas con elevación ≥ 10°, en las tres secuencias:

| predicho \ observado | usado | trackeado, no usado | no trackeado |
|---|---|---|---|
| LOS | 8552 | 11 | 0 |
| atenuado (follaje) | 1319 | 0 | 0 |
| bloqueado | 8330 | 333 | 181 |

![confusión](figures/confusion.png)

- **LOS y atenuado** se confirman casi al 100 %.
- **Bloqueado** se observa como "usado" el 94 % de las veces. El observable "trackeado o no" casi no
  discrimina con este receptor, porque sigue señales de hasta 8 dB-Hz (percentil 1). **El observable útil es el C/N0.**

### 5.4 C/N0: simulado frente a real

| estado predicho / segmento | n | C/N0 real (media) | real − nominal (media ± σ) |
|---|---|---|---|
| LOS / todos | 8563 | 43,8 | +0,8 ± 4,6 |
| atenuado / todos | 1319 | 40,2 | +0,3 ± 5,0 |
| bloqueado / indoor | 5756 | 15,6 | −26,7 ± 6,1 |
| bloqueado / transition | 1543 | 27,3 | −14,5 ± 7,9 |
| bloqueado / facade | 703 | 28,0 | −12,0 ± 4,8 |
| bloqueado / trees | 317 | 27,6 | −10,5 ± 4,5 |
| bloqueado / open | 344 | 25,1 | −12,3 ± 5,4 |

- La correlación de Pearson entre el C/N0 nominal (por elevación) y el real es **0,62** para los LOS en cielo
  abierto, y 0,24 para todos los satélites: el estado de visibilidad explica la mayor parte de la varianza,
  no la elevación.
- **Bloqueados en exterior, según el margen de obstrucción** (cuántos grados sobresale el obstáculo del
  modelo por encima del satélite en su azimut):

| margen | n | trackeados | usados | C/N0 − nominal |
|---|---|---|---|---|
| 0–2° | 268 | 100 % | 99 % | −9,1 dB |
| 2–5° | 252 | 100 % | 100 % | −10,3 dB |
| 5–10° | 444 | 96 % | 94 % | −12,2 dB |
| 10–20° | 453 | 98 % | 97 % | −12,2 dB |
| 20–90° | 766 | 96 % | 93 % | −12,1 dB |

- **Diagnóstico.** Si el problema fueran alturas mal puestas en el modelo, los márgenes pequeños tendrían
  C/N0 nominal y los grandes no se seguirían. Lo que se ve es una pérdida casi constante de unos 12 dB, con
  algo menos de pérdida en el borde (difracción). Es la firma de **señales NLOS reflejadas** en exterior y de
  **transmisión a través de techos y muros** en interior (unos 27 dB).

![C/N0](figures/cn0_by_state.png)

### 5.5 Skyplots con obstrucciones

![skyplots gi1](figures/skyplots_gi1.png)

- **Lectura:** sombra naranja = cielo bloqueado; sombra verde = follaje; puntos = satélites coloreados por
  estado predicho; etiqueta = PRN y C/N0 real.
- Hay figuras equivalentes para [gi2](figures/skyplots_gi2.png) y [gb1](figures/skyplots_gb1.png), y una
  animación de gi1 en [animation_gi1.gif](figures/animation_gi1.gif).

### 5.6 Mapa en rejilla

Satélites utilizables y HDOP a una hora dada, a mitad de gi1:

![rejilla](figures/grid_map.png)

### 5.7 Error real y covarianza reportada

| segmento (3 secuencias) | error horizontal real, mediana | p95 | hAcc mediana | % error ≤ hAcc | NEES 2D medio (NAV-COV) |
|---|---|---|---|---|---|
| open | 0,8–0,9 m | 0,9–4,0 m | 1,0–1,3 m | 84–100 % | 1,0–1,5 |
| trees | 0,6–0,9 m | 1,6–3,3 m | 1,1–1,5 m | 77–100 % | 0,8–1,6 |
| facade | 1,2–1,5 m | 2,8–6,4 m | 1,3–1,5 m | 54–67 % | 2,0–2,1 |
| transition | 2,1–5,7 m | 6,0–8,6 m | 1,7–4,4 m | 50–78 % | 1,8–7,3 |
| indoor | 15,7 / 32,6 m | 26 / 43 m | 17 / 15 m | 45 / 23 % | 4,6 / 6,5 |

- En cielo abierto y bajo árboles la covarianza del receptor es honesta o conservadora: el NEES vale 1 a 1,5
  y lo esperado son 2.
- Junto a fachadas y en transiciones es optimista.
- En interior es muy optimista, sobre todo en gi2 (error de 33 m con hAcc de 15 m).
- También se ve el filtro del receptor: al entrar mantiene un error pequeño durante decenas de segundos y
  después diverge.
- Este es el objetivo de la fase 2: reproducir con la simulación la diferencia entre covarianza y error.

![CDF](figures/real_error_cdf.png)

### 5.8 Sensibilidad (fase 1)

| variante | sim − real usados (open / facade / transition) | real − nominal del C/N0 en "atenuados" |
|---|---|---|
| base (máscara 10°, árboles en la pose) | −1,3 / −4,4 / −10,8 | +0,33 dB |
| máscara 5° | +0,3 / −3,2 / −9,8 | +0,33 |
| máscara 15° | −3,2 / −5,9 / −11,7 | +0,33 |
| árboles donde los pone la malla (+2,9 m) | −1,3 / −4,3 / −10,8 | +0,04 |
| sin árboles | −1,3 / −4,3 / −10,8 | — |

- Con una máscara de 5° el número de satélites cuadra mejor, pero **no la cambio**: los datos muestran que la
  máscara real es 10°. El déficit de unos 1,3 satélites en cielo abierto son NLOS que el receptor usa, así
  que es física pendiente de la fase 2, no un parámetro.
- La posición de los árboles no cambia nada medible: el follaje no atenúa en estos datos.

## 6. Hipótesis asumidas

1. **C/N0 nominal** de 30 a 46 dB-Hz según la elevación (supuesto genérico de antena de parche; los datos lo
   confirman a +0,8 dB, así que no ha hecho falta recalibrarlo).
2. **Residuo atmosférico** del receptor: 50 % iono y 10 % tropo. Supuesto, todavía no validable: hacen falta
   pseudorangos y eso es fase 2.
3. **Atmósfera estándar** con un 50 % de humedad. La altura del origen es elipsoidal: la z = 0 del mundo está a
   730,25 m, estimado a partir del GNSS en cielo abierto, lo que da 680 m sobre el geoide, coherente con los
   679,31 m del SDF.
4. **Georreferencia nominal** del mapa (UTM 30N), verificada a 0,3 m frente a la estimada.
5. **Árboles** como elipsoides cerrados de dimensiones fijas por especie, centrados en la posición de la
   ortofoto.
6. **GT** con `old2new` (residuo 0,05 m), ya que el GT corregido se perdió el 15 de diciembre.

## 7. Limitaciones

- **Modelo del edificio 3 poco preciso:**
  - las alas tienen muros de 3,5 m sin tejado;
  - el tejado del cuerpo escaneado está a 8 m por suposición;
  - el vidrio del hall es transparente para el LiDAR y no está en el escaneo;
  - las alturas del resto del campus están modeladas a mano.

  La segmentación facade/transition y los márgenes de obstrucción heredan estos errores.
- **Árboles:** posición de ortofoto, forma genérica y sin estado de hoja.
- **Observables:** sin RAWX no hay pseudorangos reales, así que no se pueden validar los sesgos por satélite
  ni recalcular una SPP propia. El GSV redondea elevación y azimut a grados enteros.
- **"Trackeado" no discrimina:** el receptor sigue señales de hasta 8 dB-Hz (percentil 1), así que la matriz
  de confusión binaria es poco informativa. Lo útil son el C/N0 y el error.
- **Calidad del GT en interior:** viene de la localización LiDAR (posegraph). No es un problema para errores
  GNSS de decenas de metros.

## 8. Qué cambiaría para mejorar el ajuste sim-real

1. **Fase 2, lo que falta físicamente:**
   - pérdida por penetración por material (techo y muros: unos 20 a 30 dB, a contrastar con los −27 dB
     medidos en interior);
   - NLOS por reflexión de un rebote, con −10 a −13 dB, que encaja con el exterior.

   Sin esto el simulador no reproduce al receptor junto a edificios ni en interior.
2. **Alturas reales del edificio 3:** catastro o LiDAR PNOA, o medirlas. Es lo que más mejoraría la
   geometría.
3. **Árboles:** LiDAR PNOA (clases 3 a 5) en lugar de las instancias de la ortofoto, y el estado de hoja según
   la fecha.
4. **Configurar el receptor para grabar RXM-RAWX y NAV-SAT en las próximas grabaciones.** Daría pseudorangos,
   flags por satélite y la posibilidad de una SPP propia: es lo que más aumentaría el valor de la validación.

## 9. Preguntas para tu revisión antes de la fase 2

1. **Material bloqueado.** ¿Te parece bien que en la fase 2 "bloqueado" pase a ser "atenuado por material"
   (pérdida configurable por cada cruce de hormigón, vidrio o metal), además de las reflexiones? Los datos lo
   piden, y el enunciado original solo contempla bloqueado, reflejado o follaje.
2. **Vegetación.** ¿Mantengo la atenuación de ITU-R P.833 como valor por defecto documentado, y reporto como
   hallazgo que en noviembre no se observa?
3. **Tejados y alturas.** ¿Tienes alguna fuente de alturas (catastro, planos) para las alas del edificio 3?
