# Informe fase 2: reflexiones, NLOS, multipath, vegetación, receptor y solución

Fecha: 2026-12-15. Todo se regenera con `make validate`, y la sensibilidad con `make sensitivity2`. Las tablas
completas están en [`phase2_metrics.md`](phase2_metrics.md) y [`phase2_sensitivity.md`](phase2_sensitivity.md).

## 1. Resumen

- **Implementado** (63 tests del núcleo):
  - reflexión especular de un rebote sobre planos dominantes, con comprobación de que el punto P está en la
    superficie real y de que los tramos R→P y P→satélite están libres;
  - coeficientes de Fresnel ITU-R P.2040 con polarización circular (RHCP a LHCP);
  - pérdida por penetración en losas;
  - DLL no coherente early-minus-late numérico para BPSK y BOC(1,1), con spacing configurable;
  - atenuación por follaje;
  - receptor con C/N0, umbral de tracking y ruido térmico del DLL; WLS con un reloj por constelación; tres
    covarianzas (la que reporta el receptor, UERE nominal y "honesta");
  - nodo ROS 2 con `NavSatFix`;
  - herramienta que reescribe un bag con el GNSS simulado.
- **Alturas de edificios (lo que pediste buscar):** no hacen falta planos. Hay dos fuentes públicas a las que
  se accede por servicio web desde aquí:
  - **Catastro INSPIRE** da la huella y las plantas sobre rasante de las 58 partes del campus;
  - el **MDS normalizado del IGN** (LiDAR PNOA) da la altura sobre el suelo a 2,5 m.

  Edificio 3: cuerpo central **17 m (4 plantas)**, bloque norte **12 m (3 plantas)**, conector del hall de una
  planta. Con eso se construye la escena v2.
- **En exterior el simulador queda en el orden correcto, pero sale pesimista:**

  | segmentos open / trees / facade | mediana del error horizontal | covarianza reportada |
  |---|---|---|
  | simulado | 1,7 / 1,8 / 2,5 m | 64–70 % de épocas dentro de 1σ |
  | real | 0,8 / 0,7 / 1,1 m | 78–99 % dentro de 1σ |

  La causa principal está diagnosticada: el error real tiene una autocorrelación de 0,95 a 1 s porque el
  u-blox filtra (Kalman y suavizado por portadora), mientras que el SPP simulado, época a época, es blanco
  (autocorrelación −0,03). No lo he ajustado. En la sección 7 hay una propuesta para modelarlo.
- **C/N0 por satélite: mejora clara frente a la fase 1.** La correlación de Pearson entre simulado y real pasa
  de 0,41 a **0,74**, y el RMSE baja de 9,9 a **7,6 dB**. En interior el RMSE baja de 23 a 8 dB gracias a la
  penetración.
- **En interior no se reproduce al receptor:**
  - el simulador pierde la mayoría de los satélites y solo tiene fix en el 27 % de las épocas, con errores de
    cientos de metros;
  - el receptor real mantiene el fix al 100 % con 14 a 16 satélites a unos 15 dB-Hz y 17 a 33 m de error.

  Hay dos causas, ambas documentadas: (a) las fachadas del modelo son hormigón ciego (Catastro no tiene
  ventanas), y (b) el filtro de navegación del receptor real mantiene la solución.
- **NLOS:** los 504 satélite-época en los que el simulador predice NLOS los usó también el receptor real. El
  tipo de camino predicho no se puede contrastar uno a uno sin observables raw, pero el C/N0 de esos casos
  coincide con el real (+0,8 dB en el segmento facade).

## 2. Escena v2 (Catastro + IGN)

Se genera con `python -m gnss_sim_tools.catastro_scene --fetch` (`make scene_v2`). Las fuentes quedan
guardadas en `data/urjc/sources/`.

1. **Catastro.** Servicio WFS INSPIRE
   `http://ovc.catastro.meh.es/INSPIRE/wfsBU.aspx`, consulta `GETBUILDINGPARTBYPARCEL`, parcela
   `0595101VK3509N` (el campus): 58 partes de edificio con su huella en ETRS89 / UTM 30N y
   `numberOfFloorsAboveGround`.
2. **IGN, MDS normalizado.** WCS `https://wcs-mds.idee.es/mds`, coberturas `mdsn_e025` (edificios) y
   `mdsn_v025` (vegetación). Es la altura sobre el terreno a 2,5 m, en metros enteros, derivada del LiDAR
   PNOA.
3. **Desplazamiento entre la huella de Catastro y el frame del mapa.** Lo estimo alineando las huellas con los
   muros del escaneo LiDAR del edificio 3 (chamfer robusto): (−0,6, +3,2) m, con el residuo bajando de 0,73 a
   0,46 m.
   - La deriva ETRS89–ITRF desde 1989 explica unos 0,7 m.
   - El resto (unos 2,5 m al norte) es una discrepancia entre la cartografía catastral y el frame del mapa
     del GT. Con lo que tengo no puedo decir cuál de los dos está mal. El GNSS en cielo abierto fija el frame
     del mapa a 0,3 m (fase 1), así que lo más probable es la cartografía catastral.
   - Para la simulación solo importa la coherencia entre el modelo y el GT, y esa la da el alineamiento con
     el propio LiDAR.
4. **Extrusión.** Cada parte va desde el suelo de la escena Gazebo hasta su altura:
   - la altura es la mediana de los píxeles de edificio dentro de la huella, si hay 6 o más;
   - si no, plantas × altura de planta (4,5 m: la mediana de altura / plantas de las partes que tienen
     ambas);
   - se pone un forjado por planta (plantas − 1). Así, un rayo desde la planta baja cruza todos los forjados.
   - Fachadas: material `facade` (hormigón de 0,2 m con una fracción de ventana configurable, 0 por defecto).
   - Forjados y cubierta: hormigón de 0,2 m.
5. **Vegetación.** Copas de Gazebo (como en la fase 1) o columnas del MDSn de vegetación. Esta segunda opción
   va a la sensibilidad.

![escena v2](figures/p2_scene_v2.png)

La escena v1 (Gazebo) se sigue pudiendo usar, pero no sirve para penetración: la malla de vóxeles del escaneo
tiene cara de entrada y de salida en cada muro, así que cuenta cada muro dos veces.

## 3. Física implementada

### 3.1 Reflexión especular de un rebote (`reflection.py`)

- **Planos dominantes:** triángulos opacos (salvo suelo) agrupados por normal (bins de 3°) y offset (bins de
  0,3 m), quedándose con los planos de 4 m² o más.
- **Geometría**, para el receptor R, la dirección del satélite ŝ y el plano (n, d):
  - dirección de llegada del eco: u = ŝ − 2(ŝ·n)n;
  - punto de reflexión: P = R + t·u, con t = (d − n·R)/(n·u).
- **Comprobaciones:**
  - un rayo desde R por u choca primero con un triángulo *de ese plano* a distancia ≈ t (P está en la
    superficie real y R→P está libre);
  - el rayo P→ŝ está libre;
  - se acumula el follaje de ambos tramos.
- **Exceso de camino:** Δ = |R − P| − (P − R)·ŝ = t(1 − u·ŝ).
- **Tests:** muro vertical a distancia h con Δ = 2h·cos(el)·cos(Δaz), exacto a 1e-6, en cuatro geometrías;
  satélite detrás del muro; muro bajo (P por encima del borde); tramo P→satélite bloqueado; suelo
  (Δ = 2h·sin(el)); fusión de triángulos coplanares.
- La reflexión en el suelo está implementada pero desactivada por defecto. Con la antena a 0,38 m, Δ < 0,8 m:
  produce fading de C/N0 pero un error de código despreciable.

### 3.2 Amplitud de la reflexión (`materials.py`, `receiver.py`)

- **Permitividad y conductividad:** ITU-R P.2040-3, tabla 3 (hormigón, vidrio, madera, suelo seco medio; metal
  como conductor perfecto).
- **Coeficientes:** Fresnel TE/TM de semiespacio. Para polarización circular:
  Γ_co = (Γ_TE + Γ_TM)/2 y Γ_cross = (Γ_TE − Γ_TM)/2. A incidencia normal todo pasa a LHCP; rasante, se
  conserva RHCP.
- **Potencia del eco relativa al directo:**
  (|Γ_co|²·g_R(e_a) + |Γ_cross|²·g_L(e_a)) / g_R(el) · 10^(−follaje/10), donde e_a es la elevación de llegada,
  g_R el patrón RHCP y g_L = g_R − el rechazo LHCP.
  - Patrón de antena SUPUESTO: +3 dBic en el cénit, −8 dB en el horizonte, −25 dB en el nadir.
  - Rechazo LHCP SUPUESTO: 12 dB.
- **Fase del eco:** −2πΔ/λ más el argumento del Γ dominante.
- **Penetración de una losa:** absorción 8,686·α·t/cos θ_t más dos interfaces a incidencia normal; desprecia
  las reflexiones internas, que dan ±1–2 dB.
  - hormigón de 0,2 m: **10,9 dB**;
  - vidrio de 1,2 cm: 1,8 dB;
  - metal y suelo: opacos.

### 3.3 DLL (`dll.py`)

- **Autocorrelación:** BPSK R(τ) = 1 − |τ|; BOC(1,1) en forma cerrada, verificada contra la autocorrelación
  numérica de la forma de onda del chip.
- **Señal compuesta:** S(τ) = Σ_k a_k·R(τ − Δ_k)·e^{jφ_k}.
- **Discriminador:** D(τ) = |S(τ − d/2)|² − |S(τ + d/2)|². Se busca su cero estable (paso de − a +) sobre el
  pico de correlación más fuerte, en una rejilla y refinando por bisección.
- **Tests:**
  - sin multipath, error 0;
  - envolvente clásica en fase αΔ/(1+α), meseta αd/2 y cero más allá de 1 + d/2 chips;
  - en contrafase −αΔ/(1−α);
  - el correlador estrecho reduce la envolvente más de 5 veces;
  - solo NLOS: el sesgo es igual al retardo;
  - BOC(1,1).
- **Ruido térmico:** σ² = B_L·d/(2·C/N0)·[1 + 2/((2 − d)·T·C/N0)] (NC-EMLP).

![envolvente](figures/dll_envelope.png)

### 3.4 Receptor (`receiver.py`, `simulator.py: GnssSimulator.measure`)

- **Camino directo:** pérdida = follaje (0,51 dB/m, Weissberger, citado en ITU-R P.833) + Σ penetraciones (cada
  cruce con su ángulo). Se calcula con `opaque_hits`, que da todas las superficies opacas a lo largo del rayo.
- **Tracking:** sobre todos los caminos a la vez. El error de código es el punto de enganche del DLL, así que
  el sesgo NLOS sale solo (si el eco es más fuerte que el directo atenuado, el DLL engancha al eco).
- **C/N0 simulado:** nominal(el) + 20·log|S(τ̂)|. Por debajo de 10 dB-Hz el satélite se pierde; el percentil 1
  de C/N0 seguido en los datos es 8 dB-Hz.
- **Tipo de camino:** LOS, LOS+multipath, NLOS (eco más fuerte que el directo), penetrado (directo a través de
  estructuras) o perdido.
- **Pseudorango:** distancia geométrica, más el error de código, el ruido térmico, el residuo iono/tropo de la
  fase 1 y un error de efemérides por satélite (SISRE 0,6 m, SUPUESTO; una muestra por satélite y semilla).
- **WLS** con Gauss-Newton y un reloj por constelación. Pesos **por C/N0**: σ² = 1 m²·10^(−(C/N0 − 45)/10).
  Por qué no por elevación está en la sección 5.
- **Covarianza:**
  - `residuals` (por defecto): factor de varianza a posteriori × (GᵀWG)⁻¹, como haría un receptor;
  - `uere`: UERE²·(GᵀG)⁻¹;
  - `honest`: H·diag(e_i² + σ_i²)·Hᵀ, con el presupuesto de error real de cada satélite.
- **Reproducible:** el ruido de cada época se siembra con (semilla, tiempo).

## 4. Validación con gi1, gi2 y gb1

Mismas épocas, GT, georreferencia nominal y definición de segmentos que en la fase 1. Los segmentos se
recalculan sobre la escena v2: hay más épocas "facade", porque los edificios son más altos.

### 4.1 Error horizontal y covarianza (las tres secuencias juntas)

| segmento | épocas | fix sim | usados sim / real | HDOP sim / real | error mediano sim / real | p95 sim / real | Wasserstein | KS | dentro de 1σ sim / real | dentro de 2σ sim / real | 1σ "honesta" sim |
|---|---|---|---|---|---|---|---|---|---|---|---|
| open | 169 | 100 % | 15,2 / 16,7 | 0,78 / 0,72 | 1,72 / 0,83 m | 3,8 / 1,9 m | 0,95 m | 0,65 | 70 / 99 % | 92 / 100 % | 100 % |
| trees | 202 | 100 % | 14,9 / 16,2 | 0,75 / 0,72 | 1,79 / 0,72 m | 4,2 / 3,2 m | 0,94 m | 0,55 | 64 / 87 % | 93 / 100 % | 100 % |
| facade | 335 | 100 % | 12,3 / 15,7 | 1,02 / 0,76 | 2,48 / 1,11 m | 8,9 / 7,5 m | 1,08 m | 0,41 | 63 / 78 % | 90 / 100 % | 99 % |
| transition | 126 | 89 % | 8,0 / 15,8 | 1,79 / 0,78 | 9,7 / 4,0 m | 282 / 13 m | 60 m | 0,42 | 64 / 63 % | 77 / 87 % | 100 % |
| indoor | 330 | 27 % | 4,1 / 14,7 | 4,7 / 0,76 | 246 / 23 m | 2070 / 41 m | 571 m | 0,82 | 32 / 30 % | 50 / 52 % | 100 % |

Todas las pruebas KS dan p < 0,05: las distribuciones simulada y real no son iguales en ningún segmento. En
exterior la diferencia es un factor de unos 2 en la mediana; Wasserstein vale aproximadamente 1 m.

![series gi1](figures/p2_timeseries_gi1.png)

Hay figuras equivalentes para [gi2](figures/p2_timeseries_gi2.png) y [gb1](figures/p2_timeseries_gb1.png).

![CDF](figures/p2_error_cdf.png)

![covarianza](figures/p2_covariance.png)

**Diferencia entre la covarianza reportada y el error real:**

- **Receptor real:** conservador en exterior (99 % dentro de 1σ en cielo abierto), pero en interior solo el
  30 % de las épocas cae dentro de 1σ y el NEES medio vale 6. Es optimista justo donde importa.
- **Receptor simulado** (covarianza por residuos): algo optimista en exterior (64–70 % dentro de 1σ frente al
  68 % ideal: casi bien calibrado) y muy optimista en transiciones e interior, donde los sesgos NLOS no
  aparecen en los residuos. Es el mismo patrón cualitativo que el real.
- **La covarianza "honesta"** cubre el 99–100 %. Es la referencia con la que medir lo que el receptor no ve.

### 4.2 C/N0 por satélite (seguidos por ambos, elevación ≥ 10°)

| segmento | n | Pearson sim | Pearson nominal fase 1 | sesgo sim − real | RMSE sim | RMSE nominal fase 1 | perdido en sim, seguido en real |
|---|---|---|---|---|---|---|---|
| todos | 11 997 | **0,74** | 0,41 | −1,8 dB | **7,6** | 9,9 | 35 % |
| indoor | 1287 | 0,47 | 0,09 | +3,7 | **8,1** | 23,0 | 73 % |
| transition | 1007 | 0,30 | −0,05 | −0,4 | 13,0 | 15,0 | 50 % |
| trees | 3011 | 0,72 | 0,75 | −3,2 | 6,5 | 4,4 | 8 % |
| facade | 4126 | 0,57 | 0,41 | −2,3 | 7,2 | 6,2 | 22 % |
| open | 2566 | 0,63 | 0,67 | −2,8 | 6,1 | 4,1 | 9 % |

Desglose por tipo de camino (sim − real):

| camino | open | trees | facade |
|---|---|---|---|
| LOS | −1,5 ± 3,3 dB | −1,9 | −1,0 |
| LOS+multipath | −4,0 | −2,0 | −1,7 |
| NLOS | — | −4,9 | **+0,8 ± 9,8** |
| penetrado (bloqueado por el modelo) | −20 | −18 | −18 |

- **LOS:** el −1,5 dB es la curva nominal supuesta, que se queda 1–1,5 dB baja. No la he recalibrado.
- **Penetrados en exterior:** el receptor los ve casi al nominal (−3 a −7 dB). No están detrás de un edificio:
  pasan rozando sus bordes, donde la escena v2 se equivoca (MDS a 2,5 m en metros enteros, huella desplazada,
  sin aleros ni retranqueos) y donde actúa la difracción, que está fuera de alcance.
- En cielo abierto y bajo árboles la fase 2 empeora un poco el RMSE frente al nominal (de 4,1 a 6,1 dB), por
  estos bordes y por el fading de los ecos. En interior y facade mejora mucho.

![C/N0](figures/p2_cn0.png)

### 4.3 Tipo de camino simulado frente a lo observado (elevación ≥ 10°)

| simulado \ observado | usado | trackeado, no usado | no trackeado |
|---|---|---|---|
| LOS | 7228 | 3 | 3 |
| LOS+multipath | 1903 | 2 | 0 |
| NLOS | 504 | 1 | 0 |
| penetrado | 2273 | 83 | 51 |
| perdido | 6293 | 255 | 127 |

El simulador pierde 6548 satélite-época que el receptor real siguió: el 59 % en interior, el 16 % en transición
y el 18 % junto a fachadas. Con fachadas ciegas, la penetración acumulada (fachada más varios forjados) supera
los 40 dB.

![skyplots gi1](figures/p2_skyplots_gi1.png)

Hay figuras equivalentes para [gi2](figures/p2_skyplots_gi2.png) y [gb1](figures/p2_skyplots_gb1.png). En los
skyplots, el color indica el camino simulado y la etiqueta es "C/N0 simulado / real".

## 5. Diagnóstico de lo que no cuadra (sin ajustar parámetros a ciegas)

1. **Primera pasada con pesos por elevación** (gb1): errores de 3,8 m en cielo abierto y de 100 a 500 m en
   transiciones.
   - Ablación: quitando el ruido térmico, 1,2 m; quitando SISRE, atmósfera o reflexiones, sin cambio. Así
     que **dominaba el ruido del DLL a C/N0 bajo**: a 12 dB-Hz, con B_L = 1 Hz, σ vale unos 140 m, y con
     pesos por elevación esos satélites pesaban igual que los buenos.
   - El receptor real usa satélites a 10–15 dB-Hz y aun así se queda en 1–2 m en exterior, así que **tiene
     que ponderar por C/N0**. Por eso el modelo por defecto pasa a ponderar por C/N0, lo que es un cambio de
     estructura del receptor, no un ajuste. La variante con pesos por elevación queda en la sensibilidad.
2. **Exterior, factor de 2 en el error.** La autocorrelación del error este a 1 s es 0,95 en el real y −0,03
   en el simulado; a 5 s, 0,76 frente a −0,04. El u-blox entrega una solución filtrada; el simulador, un SPP
   instantáneo. La sensibilidad con B_L = 0,25 Hz (equivalente a suavizar el código) muestra cuánto se
   acerca.
3. **Interior.** El receptor real usa 14 a 16 satélites a unos 15 dB-Hz (−27 dB respecto al nominal); el
   simulador, con fachadas ciegas más forjados, pierde la mayoría.
   - Un muro y una losa de hormigón ya suman 22 dB. Por un lado de la sala del hall hay vidrio que no está en
     el modelo.
   - Lo físico es modelar las ventanas. Catastro no las trae, así que es la fracción de ventana de la
     fachada, y la sensibilidad con un 30 % muestra el efecto.
   - Además, el filtro del receptor mantiene la solución en interior y eso no se modela. En gi1, al entrar, el
     error real crece de forma gradual, de unos 2 m a unos 25 m en un minuto, en lugar de saltar.
4. **NLOS en exterior** (504 casos): el C/N0 simulado coincide con el real (+0,8 dB de sesgo, σ 9,8 dB). La
   cola de errores de 100 m o más en transición viene de NLOS con ecos en fachadas a 50–100 m y de satélites
   penetrados con poco C/N0. Sin RAIM (los receptores comerciales excluyen residuos grandes) entran en la
   solución.

## 6. Sensibilidad

Se cambia un parámetro cada vez; las tres secuencias van juntas. La tabla completa está en
[`phase2_sensitivity.md`](phase2_sensitivity.md).

SENSITIVITY_TABLE

## 7. Qué cambiaría para mejorar el ajuste sim-real

1. **Modelar el filtro de navegación del receptor:** suavizado por portadora (Hatch) y un Kalman de
   posición–velocidad con la dinámica del robot. Es lo que más acercaría las distribuciones en exterior y la
   continuidad en interior. Sería una fase 3; ahora mismo queda fuera de alcance.
2. **Fachadas reales:** la fracción de ventanas por fachada a partir de fotos o del catastro de detalle
   (planos), y el vidrio del hall.
3. **Difracción en los bordes** (UTD o filo de cuchillo), para los satélites "penetrados" que en realidad
   rozan aristas.
4. **RAIM / FDE** en el receptor simulado: exclusión por test χ² de residuos.
5. **Observables raw** (RXM-RAWX, NAV-SAT) en las próximas grabaciones, para validar pseudorango a
   pseudorango y el flag NLOS por satélite.

## 8. Hipótesis, limitaciones y supuestos

- **Supuestos configurables**, todos en `config/default.yaml` y [`parameters.md`](parameters.md): patrón de
  antena y rechazo LHCP, B_L = 1 Hz, T = 20 ms, spacing de 1 chip, SISRE 0,6 m, grosor de muros y losas de
  0,2 m, fracción de ventana 0, follaje 0,51 dB/m, umbrales de 10 dB-Hz.
- **Escena v2:** alturas del MDSn con precisión de metro y fecha del LiDAR PNOA. Huellas de Catastro
  desplazadas 3,2 m (sección 2). Sin aleros, retranqueos ni ventanas.
- **Física:** un solo rebote, sin difracción ni fase de portadora, y ancho de banda de front-end infinito en
  el DLL.
- **Receptor simulado:** instantáneo (sin filtro de navegación) y sin RAIM.
- **Datos:** sin observables raw, el tipo de camino solo se contrasta a través de C/N0 y del uso.

## 9. ROS 2 y bags

- **Nodo** `gnss_sim_node` (Rolling, probado): `~/fix` (`NavSatFix` con covarianza ENU completa,
  `COVARIANCE_TYPE_KNOWN`, `STATUS_NO_FIX` sin solución), `~/satellites` (`DiagnosticArray`: camino, C/N0,
  error de código y usado, por satélite) y `~/truth`.
- **Bag:** `python -m gnss_sim_tools.bag_sim <bag> <salida> --gt urjc:gb1 [--replace /gps/fix]` escribe un mcap
  con todos los topics no excluidos más `/gnss_sim/{fix,satellites,truth}`. Probado con gb1: 219 épocas, y
  `ros2 bag info` de Rolling lo lee.
