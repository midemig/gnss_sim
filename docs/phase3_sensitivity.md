| variant | open sim_herr_med | facade sim_herr_med | transition sim_herr_med | indoor sim_fix_rate | indoor sim_herr_med | all wasserstein_m | all ks_stat | all sim_in_1sigma | all sim_in_2sigma | all sim_nees_mean |
|---|---|---|---|---|---|---|---|---|---|---|
| baseline | 1.18 | 2.46 | 2.84 | 0.83 | 15.92 | 0.99 | 0.22 | 0.09 | 0.23 | 89.62 |
| reported covariance: snapshot | 1.18 | 2.46 | 2.71 | 0.72 | 13.92 | 1.26 | 0.21 | 0.66 | 0.76 | 22.93 |
| reported covariance: max | 1.18 | 2.46 | 2.71 | 0.72 | 13.92 | 1.26 | 0.21 | 0.66 | 0.76 | 18.15 |
| smoothing 20 s | 1.19 | 1.92 | 2.98 | 0.83 | 15.87 | 1.76 | 0.24 | 0.09 | 0.22 | 44.10 |
| no code smoothing | 1.06 | 1.53 | 1.85 | 0.83 | 11.85 | 3.12 | 0.17 | 0.23 | 0.52 | 14.50 |
| no Doppler | 1.02 | 1.77 | 5.03 | 0.83 | 42.84 | 9.44 | 0.18 | 0.11 | 0.33 | 24.02 |
| dynamic model pedestrian | 1.04 | 1.80 | 2.24 | 0.83 | 15.35 | 1.96 | 0.19 | 0.08 | 0.18 | 53.32 |
| dynamic model automotive | 1.06 | 1.73 | 3.33 | 0.83 | 14.42 | 2.10 | 0.18 | 0.12 | 0.31 | 26.64 |
| innovation gate 3 sigma | 1.24 | 2.78 | 2.13 | 0.83 | 14.36 | 1.57 | 0.28 | 0.11 | 0.22 | 91.36 |
| no innovation gate | 1.01 | 1.85 | 4.18 | 0.83 | 21.10 | 4.15 | 0.20 | 0.07 | 0.19 | 692.46 |
| cnoThresh 4 SVs >= 30 dB-Hz | 1.18 | 2.46 | 2.90 | 0.15 | 13.95 | 4.72 | 0.18 | 0.26 | 0.35 | 93.68 |
| spacing 0.1 chip | 1.11 | 1.61 | 2.55 | 0.83 | 6.72 | 4.58 | 0.23 | 0.21 | 0.31 | 19.14 |
| concrete 0.1 m per crossing | 1.02 | 1.58 | 1.61 | 0.83 | 4.27 | 5.93 | 0.28 | 0.07 | 0.19 | 23.87 |
