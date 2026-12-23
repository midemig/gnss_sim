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
- fitted: rotation 1.04 deg, translation (-0.69, 0.79) m, residual rms 0.88 m, median 0.70 m, p95(all) 1.86 m
- nominal (identity): residual rms 1.87 m, mean offset (-1.19, 0.68) m
- ellipsoidal height of world z=0: 730.25 m (config origin.h = 730.25)

## gi1

segments: indoor 190, transition 40, trees 75, facade 65, open 94

### nominal georeference

| segment | epochs | sim usable | sim LOS>=10 | real used | real tracked>=10 | sim HDOP | real HDOP | sim PDOP | real PDOP | real herr med | p95 | max | hAcc med | in hAcc | in 2hAcc | NEES mean | NEES in 1s | in 2s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 464 | 7.0 | 6.1 | 14.5 | 14.6 | 0.79 | 0.74 | 1.53 | 1.29 | 2.90 | 24.19 | 26.38 | 2.91 | 0.68 | 0.90 | 3.0 | 0.72 | 0.89 |
| indoor | 190 | 0.0 | 0.0 | 14.0 | 14.4 | - | 0.79 | - | 1.35 | 14.37 | 25.24 | 26.38 | 17.32 | 0.48 | 0.82 | 4.1 | 0.54 | 0.82 |
| transition | 40 | 3.8 | 3.1 | 14.8 | 14.8 | 2.54 | 0.81 | 3.42 | 1.35 | 4.18 | 6.13 | 6.78 | 3.91 | 0.50 | 0.65 | 6.9 | 0.50 | 0.60 |
| trees | 75 | 13.6 | 11.1 | 15.0 | 14.8 | 0.79 | 0.73 | 1.52 | 1.27 | 0.91 | 1.27 | 1.47 | 1.10 | 1.00 | 1.00 | 1.1 | 1.00 | 1.00 |
| facade | 65 | 10.7 | 9.6 | 14.7 | 14.5 | 1.28 | 0.78 | 2.23 | 1.37 | 1.70 | 3.30 | 3.44 | 1.25 | 0.55 | 1.00 | 2.5 | 0.62 | 0.98 |
| open | 94 | 14.5 | 13.4 | 15.0 | 14.9 | 0.74 | 0.73 | 1.31 | 1.27 | 0.91 | 1.09 | 1.15 | 1.31 | 1.00 | 1.00 | 0.8 | 1.00 | 1.00 |

### fitted georeference

| segment | epochs | sim usable | sim LOS>=10 | real used | real tracked>=10 | sim HDOP | real HDOP | sim PDOP | real PDOP | real herr med | p95 | max | hAcc med | in hAcc | in 2hAcc | NEES mean | NEES in 1s | in 2s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 464 | 7.0 | 6.1 | 14.5 | 14.6 | 0.79 | 0.74 | 1.53 | 1.29 | 3.62 | 24.99 | 27.15 | 2.91 | 0.69 | 0.89 | 2.8 | 0.73 | 0.89 |
| indoor | 190 | 0.0 | 0.0 | 14.0 | 14.4 | - | 0.79 | - | 1.35 | 15.33 | 25.98 | 27.15 | 17.32 | 0.45 | 0.81 | 4.4 | 0.52 | 0.81 |
| transition | 40 | 3.8 | 3.1 | 14.8 | 14.8 | 2.54 | 0.81 | 3.42 | 1.35 | 5.43 | 7.28 | 8.59 | 3.91 | 0.50 | 0.70 | 6.7 | 0.50 | 0.68 |
| trees | 75 | 13.6 | 11.1 | 15.0 | 14.8 | 0.79 | 0.73 | 1.52 | 1.27 | 0.49 | 2.76 | 3.07 | 1.10 | 1.00 | 1.00 | 0.6 | 1.00 | 1.00 |
| facade | 65 | 10.7 | 9.6 | 14.7 | 14.5 | 1.28 | 0.78 | 2.23 | 1.37 | 1.28 | 5.04 | 5.17 | 1.25 | 0.71 | 1.00 | 1.7 | 0.80 | 1.00 |
| open | 94 | 14.5 | 13.4 | 15.0 | 14.9 | 0.74 | 0.73 | 1.31 | 1.27 | 0.67 | 1.89 | 2.08 | 1.31 | 1.00 | 1.00 | 0.6 | 1.00 | 1.00 |

confusion (el >= 10 deg; rows predicted, columns observed):

| predicted | used | tracked, not used | not tracked |
|---|---|---|---|
| LOS | 2850 | 0 | 0 |
| attenuated | 388 | 0 | 0 |
| blocked | 3501 | 109 | 112 |

## gi2

segments: indoor 182, transition 40, trees 99, facade 75, open 82

### nominal georeference

| segment | epochs | sim usable | sim LOS>=10 | real used | real tracked>=10 | sim HDOP | real HDOP | sim PDOP | real PDOP | real herr med | p95 | max | hAcc med | in hAcc | in 2hAcc | NEES mean | NEES in 1s | in 2s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 478 | 7.8 | 6.7 | 16.0 | 16.5 | 0.79 | 0.74 | 1.40 | 1.25 | 4.67 | 38.70 | 42.94 | 2.71 | 0.13 | 0.50 | 6.2 | 0.12 | 0.38 |
| indoor | 182 | 0.0 | 0.0 | 15.5 | 16.3 | - | 0.75 | - | 1.26 | 31.93 | 42.05 | 42.94 | 15.47 | 0.23 | 0.34 | 5.8 | 0.23 | 0.38 |
| transition | 40 | 4.4 | 4.4 | 15.8 | 15.9 | 2.27 | 0.85 | 3.20 | 1.46 | 4.84 | 10.74 | 11.09 | 4.39 | 0.47 | 1.00 | 2.6 | 0.40 | 1.00 |
| trees | 99 | 14.9 | 11.4 | 16.3 | 16.9 | 0.77 | 0.72 | 1.34 | 1.23 | 2.87 | 4.63 | 5.23 | 1.35 | 0.00 | 0.43 | 7.5 | 0.00 | 0.12 |
| facade | 75 | 11.9 | 11.2 | 16.3 | 16.4 | 1.15 | 0.89 | 1.86 | 1.52 | 2.57 | 7.87 | 8.79 | 1.31 | 0.00 | 0.89 | 5.9 | 0.00 | 0.56 |
| open | 82 | 14.5 | 13.0 | 16.3 | 16.9 | 0.79 | 0.72 | 1.40 | 1.23 | 2.51 | 5.38 | 5.68 | 1.17 | 0.00 | 0.32 | 7.6 | 0.00 | 0.21 |

### fitted georeference

| segment | epochs | sim usable | sim LOS>=10 | real used | real tracked>=10 | sim HDOP | real HDOP | sim PDOP | real PDOP | real herr med | p95 | max | hAcc med | in hAcc | in 2hAcc | NEES mean | NEES in 1s | in 2s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 478 | 7.8 | 6.7 | 16.0 | 16.5 | 0.79 | 0.74 | 1.40 | 1.25 | 3.67 | 39.40 | 43.82 | 2.71 | 0.50 | 0.73 | 3.6 | 0.51 | 0.74 |
| indoor | 182 | 0.0 | 0.0 | 15.5 | 16.3 | - | 0.75 | - | 1.26 | 32.36 | 42.76 | 43.82 | 15.47 | 0.23 | 0.28 | 6.3 | 0.23 | 0.32 |
| transition | 40 | 4.4 | 4.4 | 15.8 | 15.9 | 2.27 | 0.85 | 3.20 | 1.46 | 4.78 | 8.96 | 9.26 | 4.39 | 0.68 | 1.00 | 2.0 | 0.65 | 0.97 |
| trees | 99 | 14.9 | 11.4 | 16.3 | 16.9 | 0.77 | 0.72 | 1.34 | 1.23 | 1.02 | 3.28 | 3.91 | 1.35 | 0.76 | 1.00 | 1.6 | 0.76 | 1.00 |
| facade | 75 | 11.9 | 11.2 | 16.3 | 16.4 | 1.15 | 0.89 | 1.86 | 1.52 | 1.53 | 6.54 | 7.51 | 1.31 | 0.36 | 1.00 | 2.4 | 0.45 | 1.00 |
| open | 82 | 14.5 | 13.0 | 16.3 | 16.9 | 0.79 | 0.72 | 1.40 | 1.23 | 0.98 | 4.10 | 4.46 | 1.17 | 0.84 | 1.00 | 1.6 | 0.84 | 1.00 |

confusion (el >= 10 deg; rows predicted, columns observed):

| predicted | used | tracked, not used | not tracked |
|---|---|---|---|
| LOS | 3206 | 13 | 0 |
| attenuated | 514 | 0 | 0 |
| blocked | 3913 | 160 | 37 |

## gb1

segments: indoor 0, transition 61, trees 51, facade 22, open 86

### nominal georeference

| segment | epochs | sim usable | sim LOS>=10 | real used | real tracked>=10 | sim HDOP | real HDOP | sim PDOP | real PDOP | real herr med | p95 | max | hAcc med | in hAcc | in 2hAcc | NEES mean | NEES in 1s | in 2s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 220 | 13.1 | 11.1 | 17.4 | 17.7 | 0.78 | 0.67 | 1.31 | 1.12 | 2.52 | 6.11 | 11.33 | 1.34 | 0.08 | 0.91 | 4.3 | 0.09 | 0.81 |
| transition | 61 | 6.7 | 6.1 | 16.8 | 17.6 | 1.33 | 0.76 | 2.05 | 1.24 | 2.99 | 8.21 | 11.33 | 1.71 | 0.21 | 0.87 | 4.0 | 0.15 | 0.77 |
| trees | 51 | 16.0 | 12.7 | 17.6 | 18.0 | 0.74 | 0.65 | 1.30 | 1.09 | 2.52 | 3.56 | 3.66 | 1.51 | 0.10 | 1.00 | 4.3 | 0.18 | 1.00 |
| facade | 22 | 12.7 | 11.6 | 17.6 | 17.7 | 1.04 | 0.68 | 1.69 | 1.13 | 2.56 | 3.73 | 3.76 | 1.54 | 0.00 | 1.00 | 5.4 | 0.00 | 0.55 |
| open | 86 | 15.9 | 13.6 | 17.7 | 17.6 | 0.78 | 0.67 | 1.31 | 1.12 | 1.30 | 2.72 | 3.73 | 1.00 | 0.00 | 0.87 | 4.2 | 0.01 | 0.80 |

### fitted georeference

| segment | epochs | sim usable | sim LOS>=10 | real used | real tracked>=10 | sim HDOP | real HDOP | sim PDOP | real PDOP | real herr med | p95 | max | hAcc med | in hAcc | in 2hAcc | NEES mean | NEES in 1s | in 2s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 220 | 13.1 | 11.1 | 17.4 | 17.7 | 0.78 | 0.67 | 1.31 | 1.12 | 0.92 | 4.36 | 9.59 | 1.34 | 0.77 | 1.00 | 1.4 | 0.81 | 1.00 |
| transition | 61 | 6.7 | 6.1 | 16.8 | 17.6 | 1.33 | 0.76 | 2.05 | 1.24 | 2.40 | 6.45 | 9.59 | 1.71 | 0.54 | 1.00 | 2.1 | 0.57 | 1.00 |
| trees | 51 | 16.0 | 12.7 | 17.6 | 18.0 | 0.74 | 0.65 | 1.30 | 1.09 | 0.92 | 1.73 | 1.88 | 1.51 | 0.82 | 1.00 | 1.0 | 0.88 | 1.00 |
| facade | 22 | 12.7 | 11.6 | 17.6 | 17.7 | 1.04 | 0.68 | 1.69 | 1.13 | 1.82 | 2.95 | 3.05 | 1.54 | 0.36 | 1.00 | 2.8 | 0.59 | 1.00 |
| open | 86 | 15.9 | 13.6 | 17.7 | 17.6 | 0.78 | 0.67 | 1.31 | 1.12 | 0.60 | 1.22 | 1.77 | 1.00 | 1.00 | 1.00 | 0.7 | 1.00 | 1.00 |

confusion (el >= 10 deg; rows predicted, columns observed):

| predicted | used | tracked, not used | not tracked |
|---|---|---|---|
| LOS | 2445 | 0 | 0 |
| attenuated | 426 | 0 | 0 |
| blocked | 958 | 29 | 65 |

## All sequences: confusion (el >= 10 deg)

| predicted | used | tracked, not used | not tracked |
|---|---|---|---|
| LOS | 8501 | 13 | 0 |
| attenuated | 1328 | 0 | 0 |
| blocked | 8372 | 298 | 214 |

## All sequences: real C/N0 by predicted state (tracked, el >= 10 deg)

| state/segment | n | C/N0 mean | median | real - nominal mean | std |
|---|---|---|---|---|---|
| LOS/all | 8498 | 43.9 | 46.0 | 0.9 | 4.5 |
| LOS/transition | 676 | 42.4 | 44.0 | -0.7 | 5.8 |
| LOS/trees | 2601 | 44.0 | 46.0 | 1.1 | 4.1 |
| LOS/facade | 1723 | 44.0 | 46.0 | 0.7 | 4.9 |
| LOS/open | 3494 | 44.0 | 46.0 | 1.1 | 4.3 |
| attenuated/all | 1325 | 39.9 | 40.0 | 0.1 | 5.1 |
| attenuated/transition | 60 | 40.9 | 41.5 | 3.6 | 4.2 |
| attenuated/trees | 702 | 41.0 | 42.0 | 0.0 | 4.7 |
| attenuated/facade | 145 | 38.9 | 39.0 | 0.3 | 4.9 |
| attenuated/open | 418 | 38.2 | 39.0 | -0.4 | 5.7 |
| blocked/all | 8456 | 19.3 | 17.0 | -22.4 | 9.1 |
| blocked/indoor | 5671 | 15.3 | 15.0 | -26.9 | 6.1 |
| blocked/transition | 1511 | 27.2 | 27.0 | -14.6 | 8.0 |
| blocked/trees | 303 | 28.1 | 27.0 | -10.2 | 3.8 |
| blocked/facade | 683 | 28.2 | 27.0 | -11.9 | 4.5 |
| blocked/open | 288 | 27.7 | 27.0 | -10.0 | 3.6 |

## Blocked satellites outside buildings, by obstruction margin (el >= 10 deg)

margin: how many degrees the model obstacle rises above the satellite along its azimuth

| margin [deg] | n | tracked | used | C/N0 - nominal [dB] |
|---|---|---|---|---|
| 0-2 | 321 | 0.96 | 1.00 | -9.4 |
| 2-5 | 242 | 0.99 | 1.00 | -10.1 |
| 5-10 | 394 | 0.88 | 0.94 | -10.9 |
| 10-20 | 496 | 0.84 | 0.97 | -11.7 |
| 20-90 | 773 | 0.91 | 0.93 | -11.9 |

pearson_nominal_vs_real_LOS_open: 0.616

pearson_nominal_vs_real_all: 0.233
