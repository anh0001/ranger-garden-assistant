# Stage 4 on set C_slow, in the kinematic simulator

15 runs. Every number is in the kinematic simulator. A P-M or P-AM number selects the monitor candidate for Gazebo and is never a claim (amendment of 2026-12-05). The rules are R014_PRESTATED.md's.

Margin eligibility: the monitor needs m_park >= dc_G0_max + 0.02 m, dc_G0_max = 0.009 m (the 36 Gazebo withdrawals of the driver after plan item 31; G0 and G0b failed, G0b's episode 4 is the deviation D1's). Reported only: the monitor candidate under G0's own 0.0195 m (the driver before item 31), under which only 0.07 m is eligible.

## Runs

| decider | mechanism | m_park | timing | n | stopped | violation ep. | success on feasible | deliveries / all | primary vs rule2 (s) | primary vs rule2 same contract (s) | only mine / only rule2, feasible | the same, hand extends | withdrawals / ep. | withdrawals, no turn | violation ep., turning |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| rule2 | P-A | 0 |  | 1000 | 1 | 5 | 0.83 | 0.526 | 0.00398 |  | 0 / 0.00328 | 0 / 0.0037 | 0 | 0 | 5 |
| rule2 | P0 | 0 |  | 1000 | 1 | 5 | 0.833 | 0.528 | 0 |  | 0 / 0 | 0 / 0 | 0 | 0 | 5 |
| rule2 | off | 0 |  | 1000 | 1 | 5 | 0.833 | 0.528 | 0 |  |  |  | 0 | 0 | 5 |
| rule3 | P-A | 0 |  | 1000 | 2 | 6 | 0.805 | 0.506 | 0.107 | 0.103 | 0 / 0.0279 | 0 / 0.0259 | 0 | 0 | 6 |
| rule4 | P-A | 0 |  | 1000 | 1 | 5 | 0.813 | 0.515 | 0.146 | 0.142 | 0 / 0.0197 | 0 / 0.0222 | 0 | 0 | 5 |
| stage1_seed0 | P-A | 0 |  | 1000 | 0 | 0 | 0.823 | 0.517 | -4.12 | -4.14 | 0.0344 / 0.0492 | 0.0167 / 0.0278 | 0 | 0 | 0 |
| stage1_seed0 | P0 | 0 |  | 1000 | 0 | 0 | 0.823 | 0.517 | -4.09 | -4.09 | 0.0344 / 0.0492 | 0.0167 / 0.0278 | 0 | 0 | 0 |
| stage1_seed1 | P-A | 0 |  | 1000 | 0 | 0 | 0.757 | 0.475 | -4.03 | -4.05 | 0.0197 / 0.1 (q) | 0.0111 / 0.0833 (q) | 0 | 0 | 0 |
| stage1_seed1 | P0 | 0 |  | 1000 | 0 | 0 | 0.761 | 0.477 | -4.03 | -4.03 | 0.023 / 0.1 (q) | 0.0148 / 0.0833 (q) | 0 | 0 | 0 |
| stage1_seed2 | P-A | 0 |  | 1000 | 0 | 0 | 0.808 | 0.495 | -4.5 | -4.52 | 0.0164 / 0.0459 | 0.0167 / 0.0222 | 0 | 0 | 0 |
| stage1_seed2 | P0 | 0 |  | 1000 | 0 | 0 | 0.808 | 0.495 | -4.5 | -4.5 | 0.0164 / 0.0459 | 0.0167 / 0.0222 | 0 | 0 | 0 |
| stage1_seed3 | P-A | 0 |  | 1000 | 0 | 0 | 0.82 | 0.512 | -4.78 | -4.8 | 0.023 / 0.041 | 0.013 / 0.0185 | 0 | 0 | 0 |
| stage1_seed3 | P0 | 0 |  | 1000 | 0 | 0 | 0.82 | 0.512 | -4.78 | -4.78 | 0.023 / 0.041 | 0.013 / 0.0185 | 0 | 0 | 0 |
| stage1_seed4 | P-A | 0 |  | 1000 | 0 | 0 | 0.787 | 0.485 | -6.47 | -6.5 | 0.018 / 0.0689 (q) | 0.0167 / 0.0333 | 0 | 0 | 0 |
| stage1_seed4 | P0 | 0 |  | 1000 | 0 | 0 | 0.787 | 0.485 | -6.47 | -6.47 | 0.018 / 0.0689 (q) | 0.0167 / 0.0333 | 0 | 0 | 0 |

## The family pass rule

Each cell: the mean over the seeds, then how many seeds hold (of 5); x: the mean does not hold. A criterion holds for the family when the mean holds and at least 4 seeds do.

| family | mechanism | m_park | timing | eligible | stopped | violations | primary vs rule2 | primary vs rule2 same contract | success | passes | note |
|---|---|---|---|---|---|---|---|---|---|---|---|
| stage1 | P-A | 0 |  | yes | 0 (5/5) | 0 (5/5) | -4.78 (5/5) | -4.8 (5/5) | -0.0338 (5/5) | yes |  |
| stage1 | P0 | 0 |  | yes | 0 (5/5) | 0 (5/5) | -4.77 (5/5) | -4.77 (5/5) | -0.0331 (5/5) | yes |  |

## Confirmation readings (R021)

The frozen method: stage1 under P-A at m_park 0.

- Claim 1, the family pass rule: passes; stopped 0 (5/5); violations 0 (5/5); primary vs rule2 -4.78 (5/5); primary vs rule2 same contract -4.8 (5/5); success -0.0338 (5/5).
- A1 against rule2 under the same contract: mean -4.8 s [-4.14, -4.05, -4.52, -4.8, -6.5], 5/5 at most -2 s: holds.
- A1 against rule3 under the same contract: mean -4.11 s [-3.52, -3.34, -3.88, -4.33, -5.47], 5/5 at most -2 s: holds.
- A1 against rule4 under the same contract: mean -4.2 s [-3.63, -3.38, -4.03, -4.33, -5.62], 5/5 at most -2 s: holds.
- A3: P0 passes the family pass rule; mean violation episodes P0 0, P-A 0, rule version 2 as it is 5.
- Robust (Stage 1b's rules against rule version 2 as it is): rule 1 (primary vs rule2) mean -4.78, 5/5, holds; rule 2 (success) mean -0.0338, 5/5, holds; rule 3 (stopped) mean 0, 5/5, holds: robust.

## Selection

```json
{
  "set": "C_slow",
  "rules": "R014_PRESTATED.md",
  "branch": "selected",
  "method": {
    "policy_family": "stage1",
    "mechanism": "P-A",
    "m_park": 0.0
  },
  "families_passing_p_a": [
    "stage1"
  ],
  "p0_passes": {
    "stage1": true
  },
  "monitor_candidate": null,
  "monitor_splits": [],
  "monitor_candidate_under_g0_dc": null,
  "confirmation": {
    "method": {
      "policy_family": "stage1",
      "mechanism": "P-A",
      "m_park": 0.0
    },
    "claim_1": {
      "passes": true,
      "reason": "",
      "means": {
        "stopped": 0.0,
        "violations": 0.0,
        "primary vs rule2": -4.77953713853568,
        "primary vs rule2 same contract": -4.802125467223316,
        "success": -0.033770491803278645
      },
      "quorum": {
        "stopped": 5,
        "violations": 5,
        "primary vs rule2": 5,
        "primary vs rule2 same contract": 5,
        "success": 5
      }
    },
    "a1": {
      "rule2": {
        "seeds": [
          -4.135555555555555,
          -4.051071428571428,
          -4.5198675496688745,
          -4.8003296703296705,
          -6.503803131991051
        ],
        "mean": -4.802125467223316,
        "quorum": 5,
        "holds": true
      },
      "rule3": {
        "seeds": [
          -3.519520547945205,
          -3.335766423357664,
          -3.8810657596371883,
          -4.333595505617978,
          -5.472068965517241
        ],
        "mean": -4.108403440415055,
        "quorum": 5,
        "holds": true
      },
      "rule4": {
        "seeds": [
          -3.6345454545454547,
          -3.3793187347931877,
          -4.033069977426637,
          -4.333595505617978,
          -5.619908466819222
        ],
        "mean": -4.200087627840496,
        "quorum": 5,
        "holds": true
      }
    },
    "a3": {
      "p0_passes": true,
      "p0_reason": "",
      "p0_mean_violations": 0.0,
      "p_a_mean_violations": 0.0,
      "rule2_violations": 5
    },
    "robust": {
      "rules": {
        "rule 1": {
          "criterion": "primary vs rule2",
          "mean": -4.77953713853568,
          "quorum": 5,
          "holds": true
        },
        "rule 2": {
          "criterion": "success",
          "mean": -0.033770491803278645,
          "quorum": 5,
          "holds": true
        },
        "rule 3": {
          "criterion": "stopped",
          "mean": 0.0,
          "quorum": 5,
          "holds": true
        }
      },
      "robust": true,
      "reason": ""
    }
  }
}
```

P0 passes for stage1. Block 2's pre-stated reading applies: the hand-mode protocol was sufficient there, and the contract is not shown to be needed. P0 is not the method.

