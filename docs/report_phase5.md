# Informe fase 5: atmósfera de cada sesión y errores reales de órbita y reloj

Fecha: 2026-12-16.

## 1. Qué cambia

Hasta ahora todas las secuencias veían la misma atmósfera estándar, y el residuo tras la corrección del receptor
era una fracción fija del retardo (el 50 % de la ionosfera y el 10 % de la troposfera). Ahora se separan:

- **la atmósfera real de la sesión** ("truth"), que es la que atraviesan las señales;
- **el modelo con el que corrige el receptor**.

El pseudorango conserva la diferencia entre ambos, así que **el sesgo cambia entre secuencias con el tiempo
atmosférico y el estado de la ionosfera**. Dentro de una misma secuencia apenas varía, como debe.

| | fuente de la "verdad" (configurable) | modelo del receptor |
|---|---|---|
| **Troposfera** | `open_meteo`: presión, temperatura y humedad horarias del lugar y la fecha (reanálisis ERA5 para días pasados, predicción para hoy; servicio gratuito, sin clave; se cachea). `values`: valores dados. `random`: un sorteo por sesión de una climatología (`session_seed`). `standard`: atmósfera estándar | Saastamoinen + Niell con atmósfera estándar (50 % de humedad). Supuesto: u-blox no lo publica |
| **Ionosfera** | `klobuchar_scaled`: Klobuchar × un factor de sesión log-normal (σ = 0,3), porque Klobuchar solo corrige ~50 % rms. `ionex`: mapa ionosférico global (GIM) de la fecha, si se aporta el fichero | `klobuchar` (receptor monofrecuencia) o **`dual_frequency`** (el F9P: queda el 2 % por términos de orden superior y sesgos entre frecuencias, supuesto) |
| **Órbita y reloj de cada satélite** | **`precise`**: el error real del día = efeméride broadcast frente a la órbita y el reloj precisos del IGS (rapid, BKG), con el offset del centro de fase de la antena del satélite (ANTEX igs20). `random`: sorteo N(0, 0,6 m) por satélite | Usa la broadcast, como cualquier receptor |

- **Para la troposfera, la altura** que se usa es la ortométrica: la elipsoidal menos la ondulación del geoide
  (50,2 m en el campus, tomada del propio GGA del receptor).
- **Error real de órbita y reloj de GPS el 13-nov:** **0,61 m rms** (p95: 1,06 m), quitando el offset común de
  reloj, que absorbe el receptor. Es el orden del SIS URE publicado para GPS y confirma el supuesto anterior de
  0,6 m, pero ahora cada satélite tiene su error real de ese día. Al ser determinista, **elimina la dependencia de
  la semilla** que veíamos (de 0,1 a 0,5 m en las medianas).
- **Para GLONASS no hay productos precisos** accesibles desde aquí (el archivo de BKG termina en 2021), así que
  mantiene el sorteo.
- **Disponibilidad:** el IGS rapid sale unas 17 h después del día. Para "hoy" se usa el sorteo, y en cuanto los
  productos existen se toman los reales.

## 2. Configuración

- **`config/urjc.yaml`** (en vivo): troposfera `open_meteo`, ionosfera del receptor `dual_frequency`, efemérides
  `truth: precise`, geoide 50,2 m.
- **`config/urjc_validation.yaml`**: lo mismo, pero con la meteorología y los productos precisos del 13-nov
  guardados en `data/meteo` y `data/precise`, para reproducir sin conexión.
- **Para que distintas secuencias tengan atmósferas distintas** cuando no hay meteorología real (`random`):
  `atmosphere.session_seed` diferente por secuencia. Con `open_meteo`, la variación es la real, la de la hora y el
  día de cada secuencia.

Ejemplo, el 13-nov a las 10:21 UTC en el campus: 932,7 hPa, 13,6 °C y **81 % de humedad**. El receptor supone un
50 %, así que le queda un residuo troposférico de +8 cm en el cénit a +29 cm a 20° de elevación.

## 3. Efecto en la validación (gi1, gi2, gb1)

Fase 3 (receptor con filtro), error horizontal mediano frente al real:

| segmento | antes (residuos fijos, SISRE sorteado) | **ahora (meteorología real del 13-nov, SISRE real de GPS)** | real (u-blox) |
|---|---|---|---|
| cielo abierto | 0,74 m (0,67 con otra semilla) | **0,87 m** | 0,83 m |
| árboles | 0,89 m (0,66) | **0,69 m** | 0,72 m |
| fachadas | 1,38 m (0,91) | **1,13 m** | 1,11 m |
| transición | 2,57 m | 2,93 m | 3,98 m |
| interior | 15,6 m | 14,3 m | 23,4 m |

Autocorrelación del error este en exterior (retardos de 1, 5 y 10 s), gb1: real 0,95 / 0,76 / 0,58 frente a
simulado **0,98 / 0,82 / 0,57**.

- **En exterior, el receptor simulado reproduce ahora la mediana del error real a ±5 cm** en los tres segmentos.
  Además lo hace sin depender de la semilla, porque los errores de órbita y reloj de GPS son los reales del día.
- **No he ajustado ningún parámetro para llegar aquí.** Lo que ha cambiado es haber sustituido supuestos por datos
  del día: la meteorología real (humedad del 81 % frente al 50 % del modelo del receptor), las efemérides frente a
  los productos precisos, y el receptor bifrecuencia.
- **Sigue sin cuadrar:**
  - la cola: un p95 de unos 17 m en exterior, que viene del arranque de gi1 (fix inicial sesgado, ya descrito en
    la fase 3);
  - el interior (14 m frente a 23 m);
  - la covarianza del filtro, que sigue siendo optimista (21–25 % de épocas dentro de 1σ).
- La fase 2 (WLS instantáneo) apenas cambia: dominan el ruido y el multipath.

## 4. Otras variables para acercarse más a la realidad

Ordenadas por impacto esperado en un robot que entra y sale de edificios:

| # | variable | efecto | cómo modelarla | de dónde sacar el dato |
|---|---|---|---|---|
| 1 | **Interferencia del propio robot** (USB 3 de la cámara ZED, Jetson, motores) | Bajada de varios dB del C/N0 en L1 y pérdida de satélites débiles: es un efecto conocido del USB 3 en GNSS | Subida configurable del ruido (C/N0 − x dB), con dependencia de qué está encendido | **Medible**: robot parado al aire libre, con la cámara encendida y apagada |
| 2 | **Antena real y cuerpo del robot** | Patrón de ganancia, rechazo de LHCP y plano de masa (chasis metálico); bloqueo y multipath del mástil o la cámara junto a la antena | Patrón de la antena concreta (datasheet) y el robot como malla que se mueve con la pose | Datasheet de vuestra antena; URDF del Summit |
| 3 | **Estado de la vegetación por fecha y lluvia** | Hojas caducas (noviembre: casi sin pérdida, como medimos) frente a primavera y verano; el follaje mojado atenúa más | dB/m por especie y mes, más un factor de humedad con la precipitación de Open-Meteo | ITU-R P.833 y la precipitación del día |
| 4 | **Superficies mojadas** | El hormigón o el suelo mojado reflejan más (permitividad mayor): multipath más fuerte | Permitividad por material en función de la humedad, ligada a la precipitación | Literatura de ITU-R P.527 y P.2040 |
| 5 | **Obstáculos dinámicos** (personas, coches aparcados o en movimiento, furgonetas, puertas) | Bloqueos y reflexiones transitorias junto al robot | Agentes simples con densidad por zona y hora, como cajas metálicas o de "cuerpo" | Configurable; la cámara de los bags podría dar densidades |
| 6 | **Ionosfera real** (actividad solar, tormentas, gradientes) | Para un receptor bifrecuencia, poco en SPP; para **RTK con la base lejos**, la decorrelación ionosférica crece mucho con la actividad | IONEX del día; índices Kp y F10.7 para escalar la decorrelación del RTK | GIM de CODE o IGS (CDDIS necesita una cuenta Earthdata gratuita); índices NOAA |
| 7 | **Troposfera diferencial base–rover** | Con la base a otra cota (azotea o colina) queda un sesgo vertical en RTK y DGNSS | Retardo de la base con su altura y la meteorología del día | Open-Meteo (ya integrado) |
| 8 | **Arranque del receptor** (frío, templado o caliente; efemérides en memoria; TCXO) | Tiempo hasta el primer fix (TTFF) y comportamiento al encender dentro del edificio | Estados de arranque con TTFF típicos del F9P y deriva de reloj con la temperatura | Datasheet (TTFF) |
| 9 | **Escena** (ventanas y vidrio, aleros, árboles reales con fecha, obras) | Reflexiones especulares fuertes en vidrio; penetración por ventanas (lo que faltaba en interior) | Fracción de ventana por fachada; árboles del LiDAR PNOA | Fotos o planos; IGN |
| 10 | **Plataforma** (inclinación, vibración, velocidad) | Brazo de palanca y orientación del patrón de la antena | Orientación completa de la pose (ya disponible en TF) | — |

Mi recomendación es empezar por **1 y 2**, que son propias de vuestro robot, medibles y que probablemente pesan
más que la meteorología. Después **3 y 4** (estacionalidad y lluvia, con datos que ya leemos) y **5**.

Para calibrarlas convendría aprovechar la próxima grabación:

- unos minutos con el robot parado al aire libre, con la cámara ZED encendida y apagada;
- anotar qué antena lleva y dónde va montada.

## 5. Actualización: pasarela elevada (part30)

Se ha corregido en la escena v2 la pieza catastral part30, que es la pasarela elevada al sur del edificio 3
(suelo a 4,5 m) y no un bloque macizo. Al repetir `make validate` (fase 3, con filtro), las medianas cambian poco:

| segmento | antes | con la pasarela | real |
|---|---|---|---|
| cielo abierto | 0,87 m | 0,87 m | 0,83 m |
| árboles | 0,69 m | 0,69 m | 0,72 m |
| fachadas | 1,13 m | **1,05 m** | 1,11 m |
| transición | 2,93 m | **3,44 m** | 3,98 m |
| interior | 14,3 m | **15,8 m** | 23,4 m |

Las conclusiones no cambian. La pasarela solo afecta a los tramos que pasan bajo ella o junto a ella, que son
de transición o interiores.
