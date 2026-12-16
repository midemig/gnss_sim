# Informe fase 4: emulador del ZED-F9P con el driver real, NTRIP, enlaces de corrección y RTK (nivel A)

Fecha: 2026-12-16. Receptor: **u-blox ZED-F9P-04B-01 sobre ArduSimple simpleRTK2B**. Configuración: la del
repositorio `summitXL` (`robot_bringup/launch/sensors/gps/ardusimple.launch.py` y `config/sensors/gps/rover.yaml`,
driver KumarRobotics `ublox` v2.3.0 incluido en el repositorio, `ntrip_client` del mismo repositorio).

## 1. Qué hay

```
TF robot_gps_link ──► ublox_emulator ◄──pty /tmp/ttyGNSS_SIM──► ublox_gps_node (driver real, launch del robot)
                       (ZED-F9P)          UBX + NMEA ──►            /robot/gps/fix, navpvt, navstatus, navcov, nmea…
                          ▲                ◄── CFG-*, MON-VER poll, RTCM (desde /rtcm)
                          │ RTCM
 ntrip_caster ──NTRIP──► ntrip_client (del robot) ──/ntrip_client/rtcm──► correction_link ──/rtcm──► driver
 (base simulada)  └─────────── ~/rtcm (radio) ───────────────────────────►    (internet | radio)
```

- **`ublox_emulator`** (`gnss_sim_ros`, con la lógica en `gnss_sim_core/receiver_emulator.py`): crea un puerto
  serie virtual (pty con un enlace simbólico en `device_link`) o un socket TCP.
  - Contesta al driver como un ZED-F9P: `MON-VER` con `FWVER=HPG 1.32`, `PROTVER=27.31` y `MOD=ZED-F9P`; los
    polls de `CFG-PRT` y `CFG-GNSS`; y ACK de toda la configuración.
  - **Aplica lo que el driver configura:** frecuencia (`CFG-RATE`), modelo dinámico, máscara de elevación y
    umbral de C/N0 (`CFG-NAV5`), constelaciones (`CFG-GNSS` y `CFG-VALSET`), modo DGNSS y qué mensajes emitir
    (`CFG-MSG`).
  - Emite los mensajes UBX habilitados (`NAV-PVT`, `NAV-STATUS`, `NAV-COV`, `NAV-SAT`, `NAV-CLOCK`,
    `NAV-HPPOSLLH`, `NAV-RELPOSNED`) y el NMEA del F9P (RMC, VTG, GGA, GSA y GLL; GSV por señal L1 y L2).
  - Consume el RTCM que el driver le escribe.
- **`ntrip_caster`:** estación base simulada (posición, ruido de código y fase, error de la posición difundida)
  que emite RTCM 3.3 real: 1005, MSM4 1074/1084 y 1230. Lo sirve un caster NTRIP v1/v2 (puerto 2101,
  `/SIM_RTCM3`) y también se publica en `~/rtcm` para el camino por radio.
- **`correction_link`:** entre la fuente y el `/rtcm` del driver decide, mensaje a mensaje y según dónde está el
  robot, si llega, cuándo o si se pierde.
  - **Internet:** latencia y jitter, pérdidas aleatorias, zonas sin cobertura (polígonos) o interior bajo techo,
    y ventanas de corte programadas.
  - **Radio:** pérdida de propagación más la atenuación de los edificios entre base y robot (con el mismo
    trazado de rayos y los materiales ITU-R P.2040 *a la frecuencia de la radio*) y el follaje; sensibilidad y
    shadowing.
- **Modelo RTK de comportamiento** (`gnss_sim_core/rtk.py`): SPP → DGNSS → float → fixed, con la edad de las
  correcciones, la distancia a la base, los satélites con portadora limpia comunes con la base, los saltos de
  ciclo y el riesgo de fijado erróneo con NLOS. Todos los números son parámetros (`receiver.rtk`).
- **Un solo comando:** `ros2 launch gnss_sim_ros rtk_sim.launch.py config:=… scene:=… corrections:=ntrip|radio|off
  link:=internet|radio|none` levanta el emulador, el caster, el `ntrip_client`, el enlace y el launch del robot.

## 2. Verificado con el driver real (Rolling)

- El driver de tu repositorio (v2.3.0) compila en Rolling **sin tocar tu repositorio**. Faltaban `asio` (solo
  cabeceras: va empaquetado en `third_party/asio`), `rtcm_msgs` y `nmea_msgs` (se clonan), y las cabeceras `.h`
  de `tf2` que Rolling ya no trae (`third_party/compat_include`). Se monta con
  `third_party/setup_driver_ws.sh <ruta a summitXL>`. En Humble (lo que lleva el NUC) no hacen falta.
- `ros2 launch robot_bringup ardusimple.launch.py device:=/tmp/ttyGNSS_SIM` sin cambios en el launch:
  - el driver lee `MON-VER` ("Firmware Version: 9"), configura y termina con *"U-Blox configured
    successfully"*;
  - el emulador registra lo que se le aplica: 1000 ms × 1, modelo `portable` y constelaciones GPS, SBAS, QZSS y
    GLONASS (sin Galileo ni BeiDou), exactamente lo que dice `rover.yaml`. **Coincide con lo que se ve en los
    bags reales**, que tampoco tienen Galileo ni BeiDou.
  - El driver publica `/robot/gps/fix`, `/robot/gps/navpvt`, `/robot/navstatus`, `/robot/navcov`,
    `/robot/navrelposned`, `/robot/nmea`, etc.
- **Cadena NTRIP completa:** caster simulado → `ntrip_client` del robot (con `rtcm_message_package:=rtcm_msgs`) →
  `correction_link` → `/rtcm` → driver → emulador. Los `flags` de `NAV-PVT` que publica el driver pasan por 67
  (diffSoln + float) y llegan a 131 (diffSoln + fixed) a los ~10 s.
- **Corte de 45 s del enlace (túnel)**, medido en ROS: fixed se mantiene 10 s, después float hasta 30 s de edad
  de las correcciones, luego DGNSS; al recuperar, float y de nuevo fixed en ~10 s.

## 3. Escenarios (`python -m gnss_sim_tools.rtk_scenarios`, sin ROS, mismas clases)

A lo largo de las trayectorias reales gb1 (exterior alrededor del edificio, 218 s) y gi1 (sale del edificio 3,
lo rodea y vuelve a entrar, 462 s), con la base a 600 m al norte salvo que se indique otra cosa. Escena v2.

| escenario | fixed | float | DGNSS | SPP | 1.er fix | error en fixed (mediana / p95) | error, todas las épocas (mediana / p95) | correcciones entregadas |
|---|---|---|---|---|---|---|---|---|
| internet, gb1 | 79 % | 16 % | 5 % | 0 % | 13 s | 1,5 cm / 23 cm | 1,7 cm / 1,3 m | 99 % |
| internet, gi1 | 56 % | 2 % | 41 % | 0 % | 57 s | 25 cm / 27 cm | 26 cm / 42 m | 98 % |
| túnel de 60 s, gb1 | 59 % | 22 % | 19 % | 0,5 % | 13 s | 1,3 cm / 26 cm | 2,0 cm / 5,2 m | 71 % |
| internet sin cobertura bajo techo, gi1 | 55 % | 2 % | 13 % | 29 % | 63 s | 25 cm | 26 cm / 39 m | 58 % |
| radio 868 MHz, gi1 | 56 % | 2 % | 41 % | 0 % | 57 s | 25 cm | 26 cm / 42 m | 99 % |
| radio 868 MHz, base a 3 km, gb1 | 73 % | 22 % | 5 % | 0 % | 15 s | 0,8 cm / 1,8 cm | 1,0 cm / 1,3 m | 82 % |
| radio 2,4 GHz y 20 dBm, base a 1 km, gi1 | 39 % | 7 % | 7 % | 47 % | 103 s | 1,5 cm / 3 cm | 83 cm / 37 m | 33 % |
| radio 868 MHz y 14 dBm, base a 8 km, gb1 | 0 % | 0 % | 0 % | 100 % | — | — | 82 cm / 8,9 m | 0,5 % |
| base a 1 / 5 / 10 / 20 / 35 / 50 km, gb1 | 78 / 73 / 66 / 54 / 40 / 0 % | | | | 13 / 17 / 22 / 32 / 47 / — s | 1,5 / 0,9 / 2,1 / 2,8 / 4,0 / — cm | | |
| posición de la base difundida con 0,5 m de error | 79 % | | | | 13 s | **47 cm** | | |
| ruido de código de la base de 1 m | sin cambio en RTK; DGNSS p95 de 1,31 a 1,36 m | | | | | | | |

![líneas de tiempo](figures/rtk_timelines.png)

![distancia a la base](figures/rtk_base_distance.png)

![cobertura radio](figures/radio_margin_map.png)

Lectura:

- **Distancia a la base:** el tiempo de fijado y el error crecen con la distancia (≈ 1 cm + 1 ppm). A partir de
  35 km no fija (`max_fix_baseline_km`, supuesto): todo float, ~0,85 m.
- **Radio:** a 868 MHz y 27 dBm la radio entra en el edificio 3 desde 600 m, porque a esa frecuencia un muro de
  hormigón de 20 cm atenúa 7,4 dB (14,5 dB a 2,4 GHz) y sobra margen. A 2,4 GHz y 100 mW se pierde dentro y en la sombra del edificio, y
  la solución cae a SPP. A 8 km con 25 mW no llega nada. El mapa muestra la sombra de radio del edificio al sur.
- **Error de la base difundida:** desplaza la solución fijada entera, con una precisión aparente de centímetros
  (σ reportada de 1,5 cm con un error real de 47 cm). Es un caso claro de covarianza reportada frente a error
  real.
- **Fijados erróneos en gi1:** con NLOS cerca de las fachadas al salir, el primer fix es erróneo (25 cm, de
  `wrong_fix_offset_m`) y se mantiene. Es consecuencia de dos supuestos (`p_wrong_fix_per_nlos` = 0,1 por NLOS y
  `wrong_fix_offset_m`); se calibrarán con tu grabación RTK.

## 4. Cosas que conviene revisar en el robot antes de la grabación con RTK

1. **Las correcciones, tal como está configurado, no llegarían al receptor.**
   - El `ntrip_client` publica en `/ntrip_client/rtcm` y por defecto con `mavros_msgs`.
   - El driver se suscribe a `/rtcm` (absoluto) con `rtcm_msgs/Message`.

   Hay que lanzar el cliente con `rtcm_message_package:=rtcm_msgs` y remapear `/ntrip_client/rtcm` a `/rtcm`.
   Si el caster es VRS o de red, el cliente también necesita GGA: remapear `/robot/nmea` a
   `/ntrip_client/nmea`.
2. **`rover.yaml`:**
   - es una plantilla de C94-M8P (comentarios y `uart1.baudrate: 19200`);
   - `uart1.in: 32` (solo RTCM3) solo afecta al UART1; si las correcciones entran por USB, el F9P las acepta
     por defecto;
   - `dgnss_mode: 3` (se permite fixed) es correcto.
3. **Qué grabar:** `/robot/gps/navpvt`, `navstatus`, `navcov`, `navrelposned`, `/robot/nmea` (el GGA lleva la
   edad de las correcciones), **`/rtcm`** (qué correcciones llegaron y cuándo), y, si podéis habilitarlos, **RXM-RAWX
   y NAV-SAT** (`publish.rxm.raw`, `publish.nav.sat`).
4. **Dos receptores** (uno con RTK y otro sin): se simulan con dos `ublox_emulator` (distintos `device_link` y
   espacios de nombres), uno con correcciones y otro sin.
5. **Reloj y efemerides (actualizado 2026-12-16).** Por defecto se usan **las efemerides de hoy, a la hora que
   sea**:
   - si la configuración no indica un RINEX, el simulador descarga y cachea (en `~/.cache/gnss_sim/rinex`) el
     fichero broadcast del día simulado;
   - para el día en curso usa el de BKG que se actualiza cada 15 min, y lo refresca cuando GLONASS se queda
     antiguo; los coeficientes Klobuchar salen del último fichero IGS diario, porque el del día no los trae;
   - si el reloj de ROS no es una fecha (Gazebo arranca en 0), la simulación corre en "ahora";
   - `config/urjc.yaml` es la configuración en vivo (automática); `config/urjc_validation.yaml` fija las
     efemerides del 13-nov para las validaciones.

   Probado en vivo: con la hora real, el emulador descarga solo el fichero del día y la cadena NTRIP llega a RTK
   fixed. El driver sella `/fix` con el tiempo GNSS del `NAV-PVT`.

## 5. Correcciones a fases anteriores por conocer el receptor exacto

- **El receptor es bifrecuencia L1/L2.** En el NMEA aparecen los signal ID 1, 5 y 6 de GPS y 1 y 3 de
  GLONASS. En la fase 1 dije "solo L1": era incorrecto. El parser se quedaba con la señal más fuerte de cada
  satélite; ahora compara siempre el C/N0 de L1, que es la banda que modela el simulador.
- **Perfil URJC:** residuo ionosférico del 5 % (supuesto; la bifrecuencia elimina el primer orden), en lugar
  del 50 % de Klobuchar. Las fases 1–3 se han regenerado con estos dos cambios; ver la sección 7.

## 6. Limitaciones y supuestos de esta fase

- **RTK de nivel A:** no se simula la fase de portadora ni se resuelven ambigüedades. Los estados, tiempos y
  errores salen de los parámetros de `receiver.rtk`, documentados con su fuente cuando la hay (datasheet del
  ZED-F9P: 0,01 m + 1 ppm; `CFG-NAVSPG-CONSTR_DGNSSTO`: 60 s) y marcados como supuestos en el resto.
- **El emulador no pretende ser byte a byte un F9P:**
  - solo modela los mensajes de §1; el resto de polls de configuración responden con NAK;
  - no emite `RXM-RAWX` ni `RXM-SFRBX`;
  - el L2 del GSV es un C/N0 de L1 menos 4 dB (supuesto).
- **El error de la base y su ruido** llegan al emulador por un canal de simulación (`/ntrip_caster/truth`): un
  receptor real no los conoce. Es lo que permite reproducir su efecto.
- **Radio:** propagación log-distancia más penetración; sin difracción en esquinas ni en el terreno, cuyas
  superficies se ignoran.
- **Internet:** cobertura binaria por zonas o bajo techo; no hay un modelo de la red móvil.
- **Sin validar con datos reales de RTK**: los bags actuales no tienen correcciones. La grabación que preparáis
  es lo que permitirá calibrar `receiver.rtk`.

## 7. Efecto de las correcciones de §5 en las fases 1–3

(Regenerado con `make validate`; las tablas completas están en `phase1_metrics.md`, `phase2_metrics.md` y
`phase3_metrics.md`.)

| | antes | ahora | real |
|---|---|---|---|
| Fase 1, C/N0 real − nominal en LOS (solo L1) | +0,8 ± 4,6 dB | +0,8 ± 4,6 dB | — |
| Fase 1, Pearson nominal frente a real (LOS en cielo abierto) | 0,62 | 0,63 | — |
| Fase 2 (WLS instantáneo), error mediano open / trees / facade | 1,72 / 1,79 / 2,48 m | 1,53 / 1,77 / 2,43 m | 0,83 / 0,72 / 1,11 m |
| **Fase 3 (filtro), error mediano open / trees / facade** | 1,18 / 1,22 / 2,46 m | **0,74 / 0,89 / 1,38 m** (0,67 / 0,66 / 0,91 con otra realización del SISRE) | 0,83 / 0,72 / 1,11 m |
| Fase 3, transición / interior | 2,84 / 15,9 m | 2,57 / 15,6 m | 3,98 / 23,4 m |
| Fase 3, dentro de 1σ (covarianza del EKF) | 9 % | 15 % | 67 % |
| Fase 2, Pearson del C/N0 simulado frente al real (L1) | 0,74 | 0,73 | — |

- **El cambio relevante es el residuo ionosférico del receptor bifrecuencia.** Con él, el receptor simulado con
  filtro queda **al nivel del real en exterior** (cielo abierto: 0,74 frente a 0,83 m).
- **Lo que no he podido cuadrar sigue siendo la covarianza que reporta el filtro:** demasiado optimista.
- **El C/N0 apenas cambia** al usar solo L1, porque la señal más fuerte ya solía ser la de L1.
- **Variabilidad de la semilla.** El error de efemérides (SISRE, σ = 0,6 m) es una muestra constante por satélite.
  Al cambiar cómo se siembra (2026-12-16: por satélite, para el modo de efemerides automáticas), la mediana de la
  fase 3 pasa a 0,67 / 0,66 / 0,91 m. La realización del SISRE mueve los resultados entre 0,1 y 0,5 m, así que
  para comparar variantes hay que promediar varias semillas.
