# Phase 1 metrics

## Clock: reception stamp - GNSS UTC (NAV-PVT)
| seq | mean [s] | min | max |
|---|---|---|---|
| gi1 | 0.045 | 0.032 | 0.056 |
| gi2 | 0.045 | 0.033 | 0.055 |
| gb1 | 0.050 | 0.037 | 0.056 |

## Satellite az/el: simulated - NMEA GSV (GSV: integer degrees)

| seq | n | el mean | el max abs | az mean | az max abs | sim sats > 10 deg not in GSV |
|---|---|---|---|---|---|---|
| gi1 | 8702 | 0.04 | 1.19 | 0.03 | 3.01 | 0 |
| gi2 | 9425 | -0.01 | 1.12 | 0.09 | 2.53 | 0 |
| gb1 | 4620 | 0.00 | 1.04 | 0.15 | 1.87 | 0 |

## Georeferencing (world -> ENU, rigid 2D)

- epochs: 250 (segment open, hAcc < 3 m, > 20 s after leaving a roof), inliers 246
- fitted: rotation -0.33 deg, translation (0.04, -0.30) m, residual rms 0.88 m, median 0.70 m, p95(all) 1.86 m
- nominal (identity): residual rms 1.06 m, mean offset (0.13, -0.29) m
- ellipsoidal height of world z=0: 730.25 m (config origin.h = 730.25)

## gi1

segments: indoor 190, transition 40, trees 75, facade 65, open 94

### nominal georeference

| segment | epochs | sim usable | sim LOS>=10 | real used | real tracked>=10 | sim HDOP | real HDOP | sim PDOP | real PDOP | real herr med | p95 | max | hAcc med | in hAcc | in 2hAcc | NEES mean | NEES in 1s | in 2s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 464 | 7.0 | 6.2 | 14.5 | 14.6 | 0.79 | 0.74 | 1.52 | 1.29 | 3.93 | 25.28 | 27.44 | 2.91 | 0.67 | 0.89 | 3.1 | 0.72 | 0.89 |
| indoor | 190 | 0.0 | 0.0 | 14.0 | 14.4 | - | 0.79 | - | 1.35 | 15.67 | 26.28 | 27.44 | 17.32 | 0.45 | 0.80 | 4.6 | 0.51 | 0.81 |
| transition | 40 | 3.7 | 3.3 | 14.8 | 14.8 | 2.54 | 0.81 | 3.42 | 1.35 | 5.71 | 7.70 | 9.03 | 3.91 | 0.50 | 0.70 | 7.3 | 0.50 | 0.65 |
| trees | 75 | 13.7 | 11.1 | 15.0 | 14.8 | 0.79 | 0.73 | 1.52 | 1.27 | 0.61 | 3.14 | 3.47 | 1.10 | 1.00 | 1.00 | 0.8 | 1.00 | 1.00 |
| facade | 65 | 10.7 | 9.5 | 14.7 | 14.5 | 1.28 | 0.78 | 2.33 | 1.37 | 1.33 | 5.44 | 5.56 | 1.25 | 0.54 | 1.00 | 2.0 | 0.74 | 1.00 |
| open | 94 | 14.8 | 13.6 | 15.0 | 14.9 | 0.74 | 0.73 | 1.31 | 1.27 | 0.91 | 2.22 | 2.43 | 1.31 | 1.00 | 1.00 | 1.0 | 1.00 | 1.00 |

### fitted georeference

| segment | epochs | sim usable | sim LOS>=10 | real used | real tracked>=10 | sim HDOP | real HDOP | sim PDOP | real PDOP | real herr med | p95 | max | hAcc med | in hAcc | in 2hAcc | NEES mean | NEES in 1s | in 2s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 464 | 7.0 | 6.2 | 14.5 | 14.6 | 0.79 | 0.74 | 1.52 | 1.29 | 3.62 | 24.99 | 27.15 | 2.91 | 0.69 | 0.89 | 2.8 | 0.73 | 0.89 |
| indoor | 190 | 0.0 | 0.0 | 14.0 | 14.4 | - | 0.79 | - | 1.35 | 15.33 | 25.98 | 27.15 | 17.32 | 0.45 | 0.81 | 4.4 | 0.53 | 0.81 |
| transition | 40 | 3.7 | 3.3 | 14.8 | 14.8 | 2.54 | 0.81 | 3.42 | 1.35 | 5.43 | 7.28 | 8.59 | 3.91 | 0.50 | 0.70 | 6.7 | 0.50 | 0.68 |
| trees | 75 | 13.7 | 11.1 | 15.0 | 14.8 | 0.79 | 0.73 | 1.52 | 1.27 | 0.49 | 2.76 | 3.07 | 1.10 | 1.00 | 1.00 | 0.6 | 1.00 | 1.00 |
| facade | 65 | 10.7 | 9.5 | 14.7 | 14.5 | 1.28 | 0.78 | 2.33 | 1.37 | 1.28 | 5.04 | 5.17 | 1.25 | 0.71 | 1.00 | 1.7 | 0.80 | 1.00 |
| open | 94 | 14.8 | 13.6 | 15.0 | 14.9 | 0.74 | 0.73 | 1.31 | 1.27 | 0.67 | 1.89 | 2.08 | 1.31 | 1.00 | 1.00 | 0.6 | 1.00 | 1.00 |

confusion (el >= 10 deg; rows predicted, columns observed):

| predicted | used | tracked, not used | not tracked |
|---|---|---|---|
| LOS | 2866 | 0 | 0 |
| attenuated | 394 | 0 | 0 |
| blocked | 3479 | 109 | 112 |

## gi2

segments: indoor 182, transition 40, trees 99, facade 75, open 82

### nominal georeference

| segment | epochs | sim usable | sim LOS>=10 | real used | real tracked>=10 | sim HDOP | real HDOP | sim PDOP | real PDOP | real herr med | p95 | max | hAcc med | in hAcc | in 2hAcc | NEES mean | NEES in 1s | in 2s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 478 | 7.8 | 6.7 | 16.0 | 16.5 | 0.79 | 0.74 | 1.40 | 1.25 | 3.62 | 39.67 | 44.14 | 2.71 | 0.56 | 0.72 | 3.5 | 0.55 | 0.74 |
| indoor | 182 | 0.0 | 0.0 | 15.5 | 16.3 | - | 0.75 | - | 1.26 | 32.58 | 43.00 | 44.14 | 15.47 | 0.23 | 0.27 | 6.5 | 0.23 | 0.32 |
| transition | 40 | 4.5 | 4.5 | 15.8 | 15.9 | 1.98 | 0.85 | 2.89 | 1.46 | 4.87 | 8.58 | 8.86 | 4.39 | 0.78 | 0.97 | 1.8 | 0.65 | 0.97 |
| trees | 99 | 14.9 | 11.5 | 16.3 | 16.9 | 0.77 | 0.72 | 1.34 | 1.23 | 0.90 | 3.26 | 3.82 | 1.35 | 0.77 | 1.00 | 1.6 | 0.76 | 1.00 |
| facade | 75 | 11.9 | 11.0 | 16.3 | 16.4 | 1.15 | 0.89 | 1.86 | 1.52 | 1.16 | 6.36 | 7.33 | 1.31 | 0.67 | 1.00 | 2.0 | 0.67 | 1.00 |
| open | 82 | 14.5 | 13.0 | 16.3 | 16.9 | 0.77 | 0.72 | 1.34 | 1.23 | 0.89 | 4.01 | 4.38 | 1.17 | 0.84 | 1.00 | 1.5 | 0.84 | 1.00 |

### fitted georeference

| segment | epochs | sim usable | sim LOS>=10 | real used | real tracked>=10 | sim HDOP | real HDOP | sim PDOP | real PDOP | real herr med | p95 | max | hAcc med | in hAcc | in 2hAcc | NEES mean | NEES in 1s | in 2s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 478 | 7.8 | 6.7 | 16.0 | 16.5 | 0.79 | 0.74 | 1.40 | 1.25 | 3.67 | 39.40 | 43.82 | 2.71 | 0.50 | 0.73 | 3.6 | 0.51 | 0.74 |
| indoor | 182 | 0.0 | 0.0 | 15.5 | 16.3 | - | 0.75 | - | 1.26 | 32.36 | 42.76 | 43.82 | 15.47 | 0.23 | 0.28 | 6.3 | 0.23 | 0.32 |
| transition | 40 | 4.5 | 4.5 | 15.8 | 15.9 | 1.98 | 0.85 | 2.89 | 1.46 | 4.78 | 8.96 | 9.26 | 4.39 | 0.68 | 1.00 | 2.0 | 0.65 | 0.97 |
| trees | 99 | 14.9 | 11.5 | 16.3 | 16.9 | 0.77 | 0.72 | 1.34 | 1.23 | 1.02 | 3.28 | 3.91 | 1.35 | 0.76 | 1.00 | 1.6 | 0.76 | 1.00 |
| facade | 75 | 11.9 | 11.0 | 16.3 | 16.4 | 1.15 | 0.89 | 1.86 | 1.52 | 1.53 | 6.54 | 7.51 | 1.31 | 0.36 | 1.00 | 2.4 | 0.45 | 1.00 |
| open | 82 | 14.5 | 13.0 | 16.3 | 16.9 | 0.77 | 0.72 | 1.34 | 1.23 | 0.98 | 4.10 | 4.46 | 1.17 | 0.84 | 1.00 | 1.6 | 0.84 | 1.00 |

confusion (el >= 10 deg; rows predicted, columns observed):

| predicted | used | tracked, not used | not tracked |
|---|---|---|---|
| LOS | 3200 | 11 | 0 |
| attenuated | 533 | 0 | 0 |
| blocked | 3900 | 162 | 37 |

## gb1

segments: indoor 0, transition 61, trees 51, facade 22, open 86

### nominal georeference

| segment | epochs | sim usable | sim LOS>=10 | real used | real tracked>=10 | sim HDOP | real HDOP | sim PDOP | real PDOP | real herr med | p95 | max | hAcc med | in hAcc | in 2hAcc | NEES mean | NEES in 1s | in 2s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 220 | 13.1 | 11.3 | 17.4 | 17.7 | 0.78 | 0.67 | 1.31 | 1.12 | 0.87 | 4.00 | 9.10 | 1.34 | 0.82 | 1.00 | 1.3 | 0.85 | 1.00 |
| transition | 61 | 6.7 | 6.1 | 16.8 | 17.6 | 1.47 | 0.76 | 2.22 | 1.24 | 2.11 | 5.95 | 9.10 | 1.71 | 0.61 | 1.00 | 1.9 | 0.69 | 1.00 |
| trees | 51 | 16.1 | 12.7 | 17.6 | 18.0 | 0.72 | 0.65 | 1.27 | 1.09 | 0.74 | 1.60 | 1.76 | 1.51 | 0.88 | 1.00 | 0.9 | 0.90 | 1.00 |
| facade | 22 | 12.8 | 11.8 | 17.6 | 17.7 | 1.03 | 0.68 | 1.69 | 1.13 | 1.52 | 2.79 | 2.88 | 1.54 | 0.59 | 1.00 | 2.1 | 0.59 | 1.00 |
| open | 86 | 15.9 | 14.0 | 17.7 | 17.6 | 0.78 | 0.67 | 1.31 | 1.12 | 0.78 | 0.93 | 1.45 | 1.00 | 1.00 | 1.00 | 1.0 | 1.00 | 1.00 |

### fitted georeference

| segment | epochs | sim usable | sim LOS>=10 | real used | real tracked>=10 | sim HDOP | real HDOP | sim PDOP | real PDOP | real herr med | p95 | max | hAcc med | in hAcc | in 2hAcc | NEES mean | NEES in 1s | in 2s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 220 | 13.1 | 11.3 | 17.4 | 17.7 | 0.78 | 0.67 | 1.31 | 1.12 | 0.92 | 4.36 | 9.59 | 1.34 | 0.77 | 1.00 | 1.4 | 0.81 | 1.00 |
| transition | 61 | 6.7 | 6.1 | 16.8 | 17.6 | 1.47 | 0.76 | 2.22 | 1.24 | 2.40 | 6.45 | 9.59 | 1.71 | 0.54 | 1.00 | 2.1 | 0.59 | 1.00 |
| trees | 51 | 16.1 | 12.7 | 17.6 | 18.0 | 0.72 | 0.65 | 1.27 | 1.09 | 0.92 | 1.73 | 1.88 | 1.51 | 0.82 | 1.00 | 1.0 | 0.86 | 1.00 |
| facade | 22 | 12.8 | 11.8 | 17.6 | 17.7 | 1.03 | 0.68 | 1.69 | 1.13 | 1.82 | 2.95 | 3.05 | 1.54 | 0.36 | 1.00 | 2.8 | 0.59 | 1.00 |
| open | 86 | 15.9 | 14.0 | 17.7 | 17.6 | 0.78 | 0.67 | 1.31 | 1.12 | 0.60 | 1.22 | 1.77 | 1.00 | 1.00 | 1.00 | 0.7 | 1.00 | 1.00 |

confusion (el >= 10 deg; rows predicted, columns observed):

| predicted | used | tracked, not used | not tracked |
|---|---|---|---|
| LOS | 2486 | 0 | 0 |
| attenuated | 392 | 0 | 0 |
| blocked | 951 | 29 | 65 |

## All sequences: confusion (el >= 10 deg)

| predicted | used | tracked, not used | not tracked |
|---|---|---|---|
| LOS | 8552 | 11 | 0 |
| attenuated | 1319 | 0 | 0 |
| blocked | 8330 | 300 | 214 |

## All sequences: real C/N0 by predicted state (tracked, el >= 10 deg)

| state/segment | n | C/N0 mean | median | real - nominal mean | std |
|---|---|---|---|---|---|
| LOS/all | 8545 | 43.8 | 46.0 | 0.8 | 4.6 |
| LOS/transition | 689 | 42.3 | 44.0 | -0.7 | 5.7 |
| LOS/trees | 2610 | 43.9 | 46.0 | 1.1 | 4.2 |
| LOS/facade | 1701 | 44.0 | 46.0 | 0.6 | 5.0 |
| LOS/open | 3542 | 43.8 | 45.0 | 1.0 | 4.3 |
| attenuated/all | 1318 | 39.9 | 41.0 | 0.1 | 5.2 |
| attenuated/transition | 50 | 41.6 | 42.5 | 4.2 | 4.5 |
| attenuated/trees | 702 | 41.0 | 42.0 | -0.0 | 4.7 |
| attenuated/facade | 170 | 38.8 | 39.0 | 0.6 | 5.0 |
| attenuated/open | 396 | 38.3 | 39.0 | -0.6 | 5.9 |
| blocked/all | 8416 | 19.3 | 17.0 | -22.4 | 9.1 |
| blocked/indoor | 5672 | 15.3 | 15.0 | -26.9 | 6.1 |
| blocked/transition | 1508 | 27.2 | 27.0 | -14.7 | 8.0 |
| blocked/trees | 294 | 28.1 | 27.0 | -10.1 | 3.9 |
| blocked/facade | 680 | 28.2 | 27.0 | -11.9 | 4.6 |
| blocked/open | 262 | 27.6 | 27.0 | -9.9 | 3.6 |

## Blocked satellites outside buildings, by obstruction margin (el >= 10 deg)

margin: how many degrees the model obstacle rises above the satellite along its azimuth

| margin [deg] | n | tracked | used | C/N0 - nominal [dB] |
|---|---|---|---|---|
| 0-2 | 268 | 0.96 | 0.99 | -8.9 |
| 2-5 | 252 | 0.98 | 1.00 | -10.4 |
| 5-10 | 444 | 0.81 | 0.94 | -10.9 |
| 10-20 | 453 | 0.91 | 0.97 | -11.7 |
| 20-90 | 766 | 0.91 | 0.93 | -11.9 |

pearson_nominal_vs_real_LOS_open: 0.625

pearson_nominal_vs_real_all: 0.233
