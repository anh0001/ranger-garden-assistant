# R043: the `rechoices` column, from rows already played (2026-12-08)

## 1. The same keys in both simulators (`stage1_seed0`, P-AM at 0.07)

[kin] keys 58, [gz] R032 keys after its void keys 57 (void: [(22, 0)]), compared 57. Keys whose outcome or re-choice count differs: 0.

| [kin] outcome | [kin] re-choices | [gz] outcome | [gz] re-choices | keys |
|---|---|---|---|---|
| handover | 0 | handover | 0 | 42 |
| set_down | 3 | set_down | 3 | 8 |
| timeout | 0 | timeout | 0 | 7 |

## 2. [kin] C, initial facing under 30 degrees, delivered hand-extends rows

| decider | sign | re-choices | rows per seed | outcome | delivery window (s) | abs. offer bearing (deg) |
|---|---|---|---|---|---|---|
| stage1, P-A at 0 | no turn | 0 | 71, 26, 88, 56, 57 | handover | 27.3 | 90 |
| stage1, P-A at 0 | no turn | 1 | 17, 25, 12, 45, 26 | handover | 27.1 | 90 |
| stage1, P-A at 0 | no turn | 2 | 35, 77, 22, 26, 45 | handover | 28.0 | 90 |
| stage1, P-A at 0 | positive | 0 | 15, 6, 19, 15, 14 | handover | 27.5 | 57 |
| stage1, P-A at 0 | positive | 1 | 9, 13, 6, 12, 11 | handover | 35.3 | 56 |
| stage1, P-A at 0 | positive | 2 | 6, 10, 5, 3, 5 | handover | 31.2 | 58 |
| rule 2 as it is | no turn | 0 | 129 | handover | 51.1 | 79 |
| rule 2 as it is | positive | 0 | 11 | handover | 53.3 | 103 |
| rule 2 as it is | positive | 1 | 17 | handover | 113.7 | 42 |

## 2. [kin] C_turn, initial facing under 30 degrees, delivered hand-extends rows

| decider | sign | re-choices | rows per seed | outcome | delivery window (s) | abs. offer bearing (deg) |
|---|---|---|---|---|---|---|
| stage1, P-A at 0 | positive | 0 | 107, 29, 131, 90, 77 | handover | 27.8 | 59 |
| stage1, P-A at 0 | positive | 1 | 43, 88, 27, 79, 66 | handover | 33.6 | 60 |
| stage1, P-A at 0 | positive | 2 | 36, 66, 15, 15, 44 | handover | 27.7 | 59 |
| rule 2 as it is | positive | 0 | 75 | handover | 48.2 | 92 |
| rule 2 as it is | positive | 1 | 102 | handover | 100.4 | 48 |
