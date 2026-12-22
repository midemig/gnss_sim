# Validación RTK: grabaciones del 2026-12-22 frente al simulador

Simulado: mediana (mínimo–máximo) de 5 semillas.

## 121547: parado, NTRIP on/off (línea base 17.9 km)

| métrica | real | simulado |
|---|---|---|
| correcciones → DGNSS (s) | 2.64 | 2.6 (2.6–2.6) |
| correcciones → float (s) | 3.64 | 3.6 (3.6–3.6) |
| correcciones → fix (s) | 44.64 | 33.6 (23.6–38.6) |
| float → fix (s) | 41.00 | 30.0 (20.0–35.0) |
| fix mantenido tras cortar (s) | 59.63 | 59.6 (59.6–59.6) |
| estado final | SPP | SPP |
| fracción SPP | 0.35 | 0.3 (0.3–0.3) |
| fracción DGNSS | 0.00 | 0.0 (0.0–0.0) |
| fracción float | 0.18 | 0.1 (0.1–0.2) |
| fracción fix | 0.46 | 0.5 (0.5–0.6) |
| error H SPP mediana (m) | 1.07 | 0.8 (0.6–1.3) |
| error H DGNSS mediana (m) | 0.58 | 0.4 (0.2–0.6) |
| error H float mediana (m) | 0.21 | 0.4 (0.2–0.7) |
| error H fix mediana (m) | 0.01 | 0.0 (0.0–0.1) |
| error H exterior mediana (m) | 0.16 | 0.1 (0.1–0.1) |

## 122155: vuelta in/out (línea base 17.9 km)

| métrica | real | simulado |
|---|---|---|
| fracción SPP | 0.00 | 0.0 (0.0–0.0) |
| fracción DGNSS | 0.42 | 0.4 (0.4–0.4) |
| fracción float | 0.17 | 0.2 (0.2–0.2) |
| fracción fix | 0.41 | 0.4 (0.4–0.5) |
| error H DGNSS mediana (m) | 26.85 | 12.0 (8.0–17.4) |
| error H float mediana (m) | 5.21 | 11.2 (3.8–25.5) |
| error H fix mediana (m) | 0.00 | 0.0 (0.0–0.0) |
| error H interior mediana (m) | 22.37 | 11.5 (8.1–15.5) |
| error H exterior mediana (m) | 0.00 | 0.0 (0.0–0.0) |

## 123022: pared, NTRIP off (línea base 17.9 km)

| métrica | real | simulado |
|---|---|---|
| fix mantenido tras cortar (s) | 39.75 | 0.0 (0.0–0.0) |
| estado final | fixed | DGNSS |
| fracción SPP | 0.00 | 0.0 (0.0–0.0) |
| fracción DGNSS | 0.00 | 1.0 (1.0–1.0) |
| fracción float | 0.00 | 0.0 (0.0–0.0) |
| fracción fix | 1.00 | 0.0 (0.0–0.0) |
| error H fix mediana (m) | 0.01 | — |
| error H interior mediana (m) | 0.01 | — |

## 123022n: pared, NTRIP off (3.5 m al norte: cenit abierto en la escena) (línea base 17.9 km)

| métrica | real | simulado |
|---|---|---|
| fix mantenido tras cortar (s) | 39.75 | 39.7 (39.7–39.7) |
| estado final | fixed | fixed |
| fracción SPP | 0.00 | 0.0 (0.0–0.0) |
| fracción DGNSS | 0.00 | 0.0 (0.0–0.0) |
| fracción float | 0.00 | 0.0 (0.0–0.0) |
| fracción fix | 1.00 | 1.0 (1.0–1.0) |
| error H fix mediana (m) | 0.01 | 0.0 (0.0–0.0) |
| error H exterior mediana (m) | 0.01 | 0.0 (0.0–0.0) |

## 123248: entrada, NTRIP on (línea base 17.9 km)

| métrica | real | simulado |
|---|---|---|
| correcciones → DGNSS (s) | 2.55 | 2.6 (2.6–2.6) |
| correcciones → float (s) | 2.55 | 3.6 (3.6–3.6) |
| fracción SPP | 0.28 | 0.3 (0.3–0.3) |
| fracción DGNSS | 0.01 | 0.0 (0.0–0.0) |
| fracción float | 0.71 | 0.7 (0.7–0.7) |
| fracción fix | 0.00 | 0.0 (0.0–0.0) |
| error H SPP mediana (m) | 3.30 | 3.8 (2.0–7.9) |
| error H DGNSS mediana (m) | 1.63 | 3.3 (1.3–6.3) |
| error H float mediana (m) | 1.04 | 0.8 (0.5–1.0) |
| error H exterior mediana (m) | 1.59 | 1.1 (0.7–1.7) |

