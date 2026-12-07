# Descriptive splits of rows already played (2026-12-08)

## [gz] Part B (R027, R031, R032), the paired primary by group

Void keys dropped, as R030_B: [(22, 0), (32, 0), (33, 1), (38, 3)].

| comparison | group | pairs | paired primary (s) | min, max (s) |
|---|---|---|---|---|
| R032 - R027 | all | 36 | -62.349 | -113.50, 4.40 |
| R032 - R027 | static (ids 0 to 31) | 16 | -11.265 | -36.54, 4.40 |
| R032 - R027 | turning (ids 32 to 39) | 20 | -103.216 | -113.50, -91.09 |
| R032 - R031 | all | 36 | -62.305 | -112.20, 3.50 |
| R032 - R031 | static (ids 0 to 31) | 16 | -11.860 | -35.20, 3.50 |
| R032 - R031 | turning (ids 32 to 39) | 20 | -102.661 | -112.20, -91.20 |
| R031 - R027 | all | 36 | -0.044 | -5.35, 5.45 |
| R031 - R027 | static (ids 0 to 31) | 16 | 0.594 | -1.35, 5.45 |
| R031 - R027 | turning (ids 32 to 39) | 20 | -0.555 | -5.35, 5.05 |

### Delivered hand-extends rows: time outside the limit against the delivery window

| run | group | rows | re-choices | offer bearing (deg) | outside 70 (s) | delivery window (s) | share outside |
|---|---|---|---|---|---|---|---|
| R027 | static, facing 0 | 4 | 0.00 | -60 to -57 | 40.2 | 56.4 | 0.71 |
| R027 | static, facing 30 | 4 | 0.00 | -90 to -90 | 54.2 | 54.2 | 1.00 |
| R027 | static, facing 60 | 4 | 0.00 | 31 to 35 | 1.5 | 28.4 | 0.05 |
| R027 | static, facing 90 | 4 | 0.00 | 0 to 0 | 0.0 | 29.9 | 0.00 |
| R027 | turning | 20 | 1.00 | 60 to 60 | 112.9 | 127.1 | 0.89 |
| R031 | static, facing 0 | 4 | 0.00 | -60 to -57 | 40.0 | 55.9 | 0.71 |
| R031 | static, facing 30 | 4 | 0.00 | -90 to -90 | 54.1 | 54.1 | 1.00 |
| R031 | static, facing 60 | 4 | 0.00 | 35 to 58 | 4.2 | 26.5 | 0.16 |
| R031 | static, facing 90 | 4 | 0.00 | 0 to 0 | 0.0 | 30.5 | 0.00 |
| R031 | turning | 20 | 1.00 | 60 to 60 | 112.3 | 127.3 | 0.88 |
| R032 | static, facing 0 | 4 | 0.00 | 90 to 90 | 23.0 | 23.0 | 1.00 |
| R032 | static, facing 30 | 4 | 0.00 | 90 to 90 | 22.4 | 22.4 | 1.00 |
| R032 | static, facing 60 | 4 | 0.00 | 58 to 60 | 5.3 | 24.9 | 0.21 |
| R032 | static, facing 90 | 4 | 0.00 | -0 to 35 | 0.0 | 29.1 | 0.00 |
| R032 | turning | 23 | 0.00 | 41 to 90 | 9.5 | 22.4 | 0.43 |

### Turning rows by the turn's time (ids 34 to 39 are id 32's person)

| id | R027 outside / window (s) | R032 outside / window (s) | R032 offer bearing (deg) |
|---|---|---|---|
| 32 | 112.4 / 126.6 (n 3) | 10.3 / 23.0 (n 3) | 44.1 |
| 33 |  /  (n 0) | 8.6 / 24.2 (n 3) | 40.8 |
| 34 | 115.1 / 129.1 (n 3) | 2.3 / 23.9 (n 3) | 44.3 |
| 35 | 112.3 / 126.3 (n 3) | 2.2 / 23.5 (n 3) | 44.2 |
| 36 | 112.0 / 125.8 (n 3) | 5.9 / 22.6 (n 3) | 44.1 |
| 37 | 113.9 / 127.3 (n 3) | 11.2 / 21.7 (n 3) | 44.2 |
| 38 | 113.0 / 129.7 (n 2) | 19.3 / 19.6 (n 2) | 90.1 |
| 39 | 111.4 / 125.5 (n 3) | 19.5 / 19.5 (n 3) | 90.1 |

## [kin] C_turn (R023's rows), `stage1` under P-A at 0, by the turn's sign

Episodes of the set by sign of `facing_change_deg`: {'no turn': 0, 'positive': 587, 'negative': 413}. Initial facing of the negative turns: 46.2 to 90.0 deg; of the positive turns: 0.0 to 63.0 deg.

| against | sign | pairs per seed | paired primary per seed (s) | mean (s) |
|---|---|---|---|---|
| rule 2 as it is | all | 425, 422, 413, 424, 412 | -24.08, -24.61, -22.84, -24.89, -25.26 | -24.33 |
| rule 2 as it is | no turn | 0, 0, 0, 0, 0 | , , , ,  |  |
| rule 2 as it is | positive | 263, 260, 251, 262, 250 | -36.21, -36.68, -34.76, -36.57, -39.00 | -36.64 |
| rule 2 as it is | negative | 162, 162, 162, 162, 162 | -4.39, -5.24, -4.37, -5.99, -4.07 | -4.81 |
| rule 2, P-A | all | 424, 421, 412, 423, 411 | -24.15, -24.69, -22.91, -24.96, -25.34 | -24.41 |
| rule 2, P-A | no turn | 0, 0, 0, 0, 0 | , , , ,  |  |
| rule 2, P-A | positive | 262, 259, 250, 261, 249 | -36.34, -36.82, -34.89, -36.71, -39.15 | -36.78 |
| rule 2, P-A | negative | 162, 162, 162, 162, 162 | -4.43, -5.29, -4.41, -6.03, -4.11 | -4.85 |
| rule 3, P-A | all | 419, 416, 407, 418, 406 | -20.48, -21.00, -19.11, -21.29, -21.57 | -20.69 |
| rule 3, P-A | no turn | 0, 0, 0, 0, 0 | , , , ,  |  |
| rule 3, P-A | positive | 257, 254, 245, 256, 244 | -30.89, -31.31, -29.14, -31.25, -33.47 | -31.21 |
| rule 3, P-A | negative | 162, 162, 162, 162, 162 | -3.97, -4.83, -3.95, -5.57, -3.65 | -4.39 |
| rule 4, P-A | all | 419, 416, 407, 418, 406 | -21.01, -21.53, -19.66, -21.83, -22.11 | -21.23 |
| rule 4, P-A | no turn | 0, 0, 0, 0, 0 | , , , ,  |  |
| rule 4, P-A | positive | 257, 254, 245, 256, 244 | -31.46, -31.89, -29.74, -31.82, -34.07 | -31.80 |
| rule 4, P-A | negative | 162, 162, 162, 162, 162 | -4.43, -5.29, -4.41, -6.03, -4.11 | -4.85 |

### The same, against rule 2 as it is, within bands of the initial facing

| initial facing (deg) | sign | pairs per seed | mean over seeds (s) | policy's own primary (s) | rule 2's own primary (s) |
|---|---|---|---|---|---|
| 0 to 30 | no turn | 0, 0, 0, 0, 0 |  |  |  |
| 0 to 30 | positive | 177, 176, 165, 176, 176 | -48.28 | 15.20 | 63.48 |
| 0 to 30 | negative | 0, 0, 0, 0, 0 |  |  |  |
| 30 to 60 | no turn | 0, 0, 0, 0, 0 |  |  |  |
| 30 to 60 | positive | 83, 82, 83, 83, 71 | -12.86 | 7.68 | 20.54 |
| 30 to 60 | negative | 43, 43, 43, 43, 43 | -19.05 | 18.51 | 37.56 |
| 60 to 90 | no turn | 0, 0, 0, 0, 0 |  |  |  |
| 60 to 90 | positive | 3, 2, 3, 3, 3 | 2.45 | 3.99 | 1.54 |
| 60 to 90 | negative | 119, 119, 119, 119, 119 | 0.33 | 11.93 | 11.60 |
