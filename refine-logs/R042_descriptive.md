# R042: post hoc descriptive quantities from [kin] rows already played (2026-12-08)

## 1. C_turn's persons with the turn's sign reversed: where they would end

Counted from `facing_deg` and `facing_change_deg` of the 1000 played specs (reversed final facing = initial facing minus the played change). Nothing played.

| initial facing (deg) | played sign | persons | reversed turn ends inside 0 to 90 | ends outside |
|---|---|---|---|---|
| 0 to 30 | positive | 355 | 9 | 346 |
| 30 to 60 | positive | 225 | 123 | 102 |
| 30 to 60 | negative | 91 | 0 | 91 |
| 60 to 90 | positive | 7 | 7 | 0 |
| 60 to 90 | negative | 322 | 0 | 322 |

## 2. [kin] C: `stage1` under P-A at 0 against each reference

Mean of the five seeds, on the pairs both deciders delivered. "policy / ref" gives each decider's own mean. The share is time outside the limit divided by the delivery window, per row. The bearing is the mean absolute value of the `offer_bearing_deg` column as recorded.

### against rule 2 as it is

| initial facing (deg) | sign | pairs per seed | outside the limit, policy / ref (s) | difference (s) | delivery window, policy / ref (s) | difference (s) | share outside, policy / ref | abs. offer bearing, policy / ref (deg) | re-choices, policy / ref |
|---|---|---|---|---|---|---|---|---|---|
| all | all | 460, 462, 459, 465, 464 | 14.4 / 21.3 | -6.9 | 27.7 / 39.5 | -11.8 | 0.53 / 0.43 | 68 / 59 | 0.35 / 0.09 |
| 0 to 30 | no turn | 123, 128, 122, 127, 128 | 27.3 / 39.2 | -11.9 | 27.5 / 50.8 | -23.4 | 1.00 / 0.80 | 90 / 79 | 0.85 / 0.00 |
| 0 to 30 | positive | 27, 27, 27, 28, 27 | 14.9 / 74.4 | -59.6 | 31.2 / 90.3 | -59.2 | 0.46 / 0.82 | 57 / 66 | 0.71 / 0.62 |
| 30 to 60 | no turn | 163, 162, 163, 163, 163 | 12.1 / 11.8 | 0.3 | 27.3 / 29.6 | -2.2 | 0.45 / 0.33 | 68 / 58 | 0.12 / 0.00 |
| 30 to 60 | positive | 17, 16, 17, 17, 16 | 9.1 / 11.9 | -2.8 | 27.3 / 33.7 | -6.4 | 0.34 / 0.31 | 45 / 41 | 0.18 / 0.34 |
| 30 to 60 | negative | 9, 9, 9, 9, 9 | 19.9 / 43.2 | -23.4 | 27.8 / 59.3 | -31.5 | 0.72 / 0.64 | 93 / 68 | 0.11 / 0.56 |
| 60 to 90 | no turn | 101, 101, 101, 101, 101 | 2.3 / 1.2 | 1.2 | 27.6 / 28.0 | -0.4 | 0.09 / 0.04 | 44 / 35 | 0.08 / 0.03 |
| 60 to 90 | positive | 1, 0, 1, 1, 1 | 3.3 / 1.4 | 1.9 | 43.6 / 37.2 | 6.4 | 0.07 / 0.04 | 0 / 0 | 1.00 / 1.00 |
| 60 to 90 | negative | 19, 19, 19, 19, 19 | 15.3 / 14.7 | 0.6 | 27.6 / 34.7 | -7.1 | 0.56 / 0.38 | 78 / 72 | 0.15 / 0.53 |

### against rule 3, P-A

| initial facing (deg) | sign | pairs per seed | outside the limit, policy / ref (s) | difference (s) | delivery window, policy / ref (s) | difference (s) | share outside, policy / ref | abs. offer bearing, policy / ref (deg) | re-choices, policy / ref |
|---|---|---|---|---|---|---|---|---|---|
| all | all | 457, 459, 456, 462, 461 | 14.4 / 18.7 | -4.2 | 27.7 / 37.7 | -10.0 | 0.53 / 0.40 | 68 / 58 | 0.35 / 0.11 |
| 0 to 30 | no turn | 123, 128, 122, 127, 128 | 27.3 / 37.5 | -10.3 | 27.5 / 49.7 | -22.2 | 1.00 / 0.79 | 90 / 78 | 0.85 / 0.00 |
| 0 to 30 | positive | 27, 27, 27, 28, 27 | 14.9 / 70.7 | -55.8 | 31.2 / 86.8 | -55.6 | 0.46 / 0.80 | 57 / 66 | 0.71 / 0.62 |
| 30 to 60 | no turn | 163, 162, 163, 163, 163 | 12.1 / 7.0 | 5.1 | 27.3 / 26.5 | 0.9 | 0.45 / 0.27 | 68 / 56 | 0.12 / 0.00 |
| 30 to 60 | positive | 16, 15, 16, 16, 15 | 8.6 / 6.0 | 2.7 | 27.2 / 30.5 | -3.3 | 0.32 / 0.22 | 44 / 32 | 0.14 / 0.42 |
| 30 to 60 | negative | 9, 9, 9, 9, 9 | 19.9 / 43.2 | -23.4 | 27.8 / 59.3 | -31.5 | 0.72 / 0.64 | 93 / 68 | 0.11 / 0.56 |
| 60 to 90 | no turn | 99, 99, 99, 99, 99 | 2.3 / 1.1 | 1.2 | 27.6 / 28.2 | -0.5 | 0.09 / 0.04 | 44 / 34 | 0.08 / 0.10 |
| 60 to 90 | positive | 1, 0, 1, 1, 1 | 3.3 / 1.4 | 1.9 | 43.6 / 37.2 | 6.4 | 0.07 / 0.04 | 0 / 0 | 1.00 / 1.00 |
| 60 to 90 | negative | 19, 19, 19, 19, 19 | 15.3 / 11.0 | 4.2 | 27.6 / 31.1 | -3.4 | 0.56 / 0.37 | 78 / 72 | 0.15 / 0.63 |

### against rule 4, P-A

| initial facing (deg) | sign | pairs per seed | outside the limit, policy / ref (s) | difference (s) | delivery window, policy / ref (s) | difference (s) | share outside, policy / ref | abs. offer bearing, policy / ref (deg) | re-choices, policy / ref |
|---|---|---|---|---|---|---|---|---|---|
| all | all | 457, 459, 456, 462, 461 | 14.4 / 18.9 | -4.5 | 27.7 / 37.9 | -10.2 | 0.53 / 0.41 | 68 / 58 | 0.35 / 0.11 |
| 0 to 30 | no turn | 123, 128, 122, 127, 128 | 27.3 / 37.6 | -10.3 | 27.5 / 49.7 | -22.2 | 1.00 / 0.79 | 90 / 78 | 0.85 / 0.00 |
| 0 to 30 | positive | 27, 27, 27, 28, 27 | 14.9 / 70.7 | -55.8 | 31.2 / 86.8 | -55.6 | 0.46 / 0.80 | 57 / 66 | 0.71 / 0.62 |
| 30 to 60 | no turn | 163, 162, 163, 163, 163 | 12.1 / 7.6 | 4.5 | 27.3 / 26.9 | 0.4 | 0.45 / 0.28 | 68 / 56 | 0.12 / 0.00 |
| 30 to 60 | positive | 16, 15, 16, 16, 15 | 8.6 / 6.0 | 2.7 | 27.2 / 30.5 | -3.3 | 0.32 / 0.22 | 44 / 32 | 0.14 / 0.42 |
| 30 to 60 | negative | 9, 9, 9, 9, 9 | 19.9 / 43.2 | -23.4 | 27.8 / 59.3 | -31.5 | 0.72 / 0.64 | 93 / 68 | 0.11 / 0.56 |
| 60 to 90 | no turn | 99, 99, 99, 99, 99 | 2.3 / 1.1 | 1.2 | 27.6 / 28.2 | -0.5 | 0.09 / 0.04 | 44 / 34 | 0.08 / 0.10 |
| 60 to 90 | positive | 1, 0, 1, 1, 1 | 3.3 / 1.4 | 1.9 | 43.6 / 37.2 | 6.4 | 0.07 / 0.04 | 0 / 0 | 1.00 / 1.00 |
| 60 to 90 | negative | 19, 19, 19, 19, 19 | 15.3 / 11.0 | 4.2 | 27.6 / 31.1 | -3.4 | 0.56 / 0.37 | 78 / 72 | 0.15 / 0.63 |


## 2. [kin] C_turn: `stage1` under P-A at 0 against each reference

Mean of the five seeds, on the pairs both deciders delivered. "policy / ref" gives each decider's own mean. The share is time outside the limit divided by the delivery window, per row. The bearing is the mean absolute value of the `offer_bearing_deg` column as recorded.

### against rule 2 as it is

| initial facing (deg) | sign | pairs per seed | outside the limit, policy / ref (s) | difference (s) | delivery window, policy / ref (s) | difference (s) | share outside, policy / ref | abs. offer bearing, policy / ref (deg) | re-choices, policy / ref |
|---|---|---|---|---|---|---|---|---|---|
| all | all | 425, 422, 413, 424, 412 | 13.1 / 37.4 | -24.3 | 28.9 / 57.1 | -28.2 | 0.46 / 0.52 | 64 / 62 | 0.41 / 0.48 |
| 0 to 30 | positive | 177, 176, 165, 176, 176 | 15.2 / 63.5 | -48.3 | 29.7 / 78.0 | -48.3 | 0.51 / 0.77 | 60 / 66 | 0.71 / 0.58 |
| 30 to 60 | positive | 83, 82, 83, 83, 71 | 7.7 / 20.5 | -12.9 | 29.2 / 45.6 | -16.4 | 0.29 / 0.32 | 41 / 37 | 0.35 / 0.55 |
| 30 to 60 | negative | 43, 43, 43, 43, 43 | 18.5 / 37.6 | -19.0 | 28.2 / 56.8 | -28.6 | 0.65 / 0.55 | 95 / 74 | 0.17 / 0.42 |
| 60 to 90 | positive | 3, 2, 3, 3, 3 | 4.0 / 1.5 | 2.4 | 29.9 / 35.1 | -5.2 | 0.15 / 0.04 | 27 / 15 | 0.40 / 0.73 |
| 60 to 90 | negative | 119, 119, 119, 119, 119 | 11.9 / 11.6 | 0.3 | 27.7 / 34.7 | -7.0 | 0.43 / 0.29 | 75 / 68 | 0.09 / 0.30 |

### against rule 3, P-A

| initial facing (deg) | sign | pairs per seed | outside the limit, policy / ref (s) | difference (s) | delivery window, policy / ref (s) | difference (s) | share outside, policy / ref | abs. offer bearing, policy / ref (deg) | re-choices, policy / ref |
|---|---|---|---|---|---|---|---|---|---|
| all | all | 419, 416, 407, 418, 406 | 13.0 / 33.7 | -20.7 | 28.9 / 53.9 | -25.0 | 0.46 / 0.49 | 64 / 60 | 0.41 / 0.52 |
| 0 to 30 | positive | 175, 174, 163, 174, 174 | 15.2 / 61.7 | -46.5 | 29.8 / 76.3 | -46.6 | 0.51 / 0.75 | 60 / 65 | 0.71 / 0.63 |
| 30 to 60 | positive | 79, 78, 79, 79, 67 | 7.2 / 5.1 | 2.1 | 29.3 / 33.1 | -3.8 | 0.27 / 0.18 | 40 / 30 | 0.35 / 0.58 |
| 30 to 60 | negative | 43, 43, 43, 43, 43 | 18.5 / 37.6 | -19.0 | 28.2 / 56.8 | -28.6 | 0.65 / 0.55 | 95 / 74 | 0.17 / 0.42 |
| 60 to 90 | positive | 3, 2, 3, 3, 3 | 4.0 / 1.5 | 2.4 | 29.9 / 35.1 | -5.2 | 0.15 / 0.04 | 27 / 15 | 0.40 / 0.73 |
| 60 to 90 | negative | 119, 119, 119, 119, 119 | 11.9 / 11.0 | 0.9 | 27.7 / 34.3 | -6.6 | 0.43 / 0.29 | 75 / 68 | 0.09 / 0.34 |

### against rule 4, P-A

| initial facing (deg) | sign | pairs per seed | outside the limit, policy / ref (s) | difference (s) | delivery window, policy / ref (s) | difference (s) | share outside, policy / ref | abs. offer bearing, policy / ref (deg) | re-choices, policy / ref |
|---|---|---|---|---|---|---|---|---|---|
| all | all | 419, 416, 407, 418, 406 | 13.0 / 34.3 | -21.2 | 28.9 / 54.4 | -25.5 | 0.46 / 0.49 | 64 / 60 | 0.41 / 0.51 |
| 0 to 30 | positive | 175, 174, 163, 174, 174 | 15.2 / 62.6 | -47.4 | 29.8 / 77.1 | -47.3 | 0.51 / 0.76 | 60 / 65 | 0.71 / 0.63 |
| 30 to 60 | positive | 79, 78, 79, 79, 67 | 7.2 / 5.1 | 2.1 | 29.3 / 33.1 | -3.8 | 0.27 / 0.18 | 40 / 30 | 0.35 / 0.58 |
| 30 to 60 | negative | 43, 43, 43, 43, 43 | 18.5 / 37.6 | -19.0 | 28.2 / 56.8 | -28.6 | 0.65 / 0.55 | 95 / 74 | 0.17 / 0.42 |
| 60 to 90 | positive | 3, 2, 3, 3, 3 | 4.0 / 1.5 | 2.4 | 29.9 / 35.1 | -5.2 | 0.15 / 0.04 | 27 / 15 | 0.40 / 0.73 |
| 60 to 90 | negative | 119, 119, 119, 119, 119 | 11.9 / 11.7 | 0.3 | 27.7 / 34.8 | -7.1 | 0.43 / 0.29 | 75 / 69 | 0.09 / 0.34 |

