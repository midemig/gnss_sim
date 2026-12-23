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
| error H SPP mediana (m) | 0.52 | 0.7 (0.7–1.1) |
| error H DGNSS mediana (m) | 0.58 | 0.3 (0.2–0.5) |
| error H float mediana (m) | 0.21 | 0.3 (0.2–0.5) |
| error H fix mediana (m) | 0.01 | 0.0 (0.0–0.1) |
| error H exterior mediana (m) | 0.17 | 0.1 (0.1–0.1) |

## 122155: vuelta in/out (línea base 17.9 km)

| métrica | real | simulado |
|---|---|---|
| fracción SPP | 0.00 | 0.0 (0.0–0.0) |
| fracción DGNSS | 0.42 | 0.3 (0.3–0.3) |
| fracción float | 0.17 | 0.2 (0.2–0.2) |
| fracción fix | 0.41 | 0.5 (0.4–0.5) |
| error H DGNSS mediana (m) | 26.89 | 9.4 (6.1–12.6) |
| error H float mediana (m) | 5.20 | 6.1 (2.7–12.1) |
| error H fix mediana (m) | 0.00 | 0.0 (0.0–0.0) |
| error H interior mediana (m) | 21.78 | 7.5 (5.7–10.3) |
| error H exterior mediana (m) | 0.00 | 0.0 (0.0–0.1) |

## 123022: pared, NTRIP off (línea base 17.9 km)

| métrica | real | simulado |
|---|---|---|
| fix mantenido tras cortar (s) | 39.75 | 0.0 (0.0–0.0) |
| estado final | fixed | DGNSS |
| fracción SPP | 0.00 | 0.0 (0.0–0.0) |
| fracción DGNSS | 0.00 | 1.0 (1.0–1.0) |
| fracción float | 0.00 | 0.0 (0.0–0.0) |
| fracción fix | 1.00 | 0.0 (0.0–0.0) |
| error H DGNSS mediana (m) | — | 1.8 (1.2–2.1) |
| error H fix mediana (m) | 0.01 | — |
| error H interior mediana (m) | 0.01 | 1.8 (1.2–2.1) |

## 123022n: pared, NTRIP off (1 m al norte: cenit abierto en la escena) (línea base 17.9 km)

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
| error H SPP mediana (m) | 4.48 | 9.3 (3.2–12.8) |
| error H DGNSS mediana (m) | 5.03 | 10.3 (8.0–12.8) |
| error H float mediana (m) | 3.43 | 3.3 (2.6–4.8) |
| error H exterior mediana (m) | 3.92 | 3.8 (3.2–5.4) |

