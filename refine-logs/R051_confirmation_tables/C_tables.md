# Stage 4 on set C, in the kinematic simulator

20 runs. Every number is in the kinematic simulator. A P-M or P-AM number selects the monitor candidate for Gazebo and is never a claim (amendment of 2026-12-05). The rules are R014_PRESTATED.md's.

Margin eligibility: the monitor needs m_park >= dc_G0_max + 0.02 m, dc_G0_max = 0.009 m (the 36 Gazebo withdrawals of the driver after plan item 31; G0 and G0b failed, G0b's episode 4 is the deviation D1's). Reported only: the monitor candidate under G0's own 0.0195 m (the driver before item 31), under which only 0.07 m is eligible.

## Runs

| decider | mechanism | m_park | timing | n | stopped | violation ep. | success on feasible | deliveries / all | primary vs rule2 (s) | primary vs rule2 same contract (s) | only mine / only rule2, feasible | the same, hand extends | withdrawals / ep. | withdrawals, no turn | violation ep., turning |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| rule2 | P-A | 0 |  | 1000 | 4 | 6 | 0.831 | 0.526 | 0.00839 |  | 0 / 0.00492 | 0 / 0.00556 | 0 | 0 | 6 |
| rule2 | P0 | 0 |  | 1000 | 4 | 6 | 0.836 | 0.529 | 0 |  | 0 / 0 | 0 / 0 | 0 | 0 | 6 |
| rule2 | off | 0 |  | 1000 | 4 | 6 | 0.836 | 0.529 | 0 |  |  |  | 0 | 0 | 6 |
| rule3 | P-A | 0 |  | 1000 | 5 | 8 | 0.823 | 0.517 | -2.58 | -2.59 | 0 / 0.0115 | 0 / 0.00741 | 0 | 0 | 8 |
| rule4 | P-A | 0 |  | 1000 | 4 | 7 | 0.828 | 0.524 | -2.34 | -2.35 | 0 / 0.00656 | 0 / 0.00741 | 0 | 0 | 7 |
| stage1_seed0 | P-A | 0 |  | 1000 | 0 | 1 | 0.834 | 0.525 | -6.33 | -6.37 | 0.0344 / 0.0377 | 0.0167 / 0.0148 | 0 | 0 | 1 |
| stage1_seed0 | P0 | 0 |  | 1000 | 0 | 1 | 0.834 | 0.525 | -6.34 | -6.34 | 0.0344 / 0.0377 | 0.0167 / 0.0148 | 0 | 0 | 1 |
| stage1_seed0 | off | 0 |  | 1000 | 0 | 1 | 0.849 | 0.536 | -6.84 | -6.84 | 0.0311 / 0.0197 | 0.0241 / 0.00185 | 0 | 0 | 1 |
| stage1_seed1 | P-A | 0 |  | 1000 | 0 | 1 | 0.821 | 0.515 | -7.27 | -7.31 | 0.0197 / 0.0361 | 0.0111 / 0.0111 | 0 | 0 | 1 |
| stage1_seed1 | P0 | 0 |  | 1000 | 0 | 1 | 0.825 | 0.517 | -7.28 | -7.28 | 0.023 / 0.0361 | 0.0148 / 0.0111 | 0 | 0 | 1 |
| stage1_seed1 | off | 0 |  | 1000 | 0 | 1 | 0.821 | 0.51 | -7.49 | -7.49 | 0.018 / 0.0344 | 0.0185 / 0.013 | 0 | 0 | 1 |
| stage1_seed2 | P-A | 0 |  | 1000 | 0 | 1 | 0.813 | 0.499 | -6.41 | -6.45 | 0.0164 / 0.041 | 0.0167 / 0.0167 | 0 | 0 | 1 |
| stage1_seed2 | P0 | 0 |  | 1000 | 0 | 1 | 0.813 | 0.499 | -6.42 | -6.42 | 0.0164 / 0.041 | 0.0167 / 0.0167 | 0 | 0 | 1 |
| stage1_seed2 | off | 0 |  | 1000 | 0 | 1 | 0.816 | 0.51 | -6.5 | -6.5 | 0.023 / 0.0443 | 0.0204 / 0.00556 | 0 | 0 | 1 |
| stage1_seed3 | P-A | 0 |  | 1000 | 1 | 2 | 0.831 | 0.52 | -6.62 | -6.65 | 0.023 / 0.0295 | 0.013 / 0.00556 | 0 | 0 | 2 |
| stage1_seed3 | P0 | 0 |  | 1000 | 1 | 2 | 0.831 | 0.52 | -6.63 | -6.63 | 0.023 / 0.0295 | 0.013 / 0.00556 | 0 | 0 | 2 |
| stage1_seed3 | off | 0 |  | 1000 | 1 | 2 | 0.856 | 0.545 | -7.06 | -7.06 | 0.0295 / 0.0115 | 0.0185 / 0.00185 | 0 | 0 | 2 |
| stage1_seed4 | P-A | 0 |  | 1000 | 0 | 1 | 0.81 | 0.5 | -7.85 | -7.89 | 0.018 / 0.0459 | 0.0167 / 0.00741 | 0 | 0 | 1 |
| stage1_seed4 | P0 | 0 |  | 1000 | 0 | 1 | 0.81 | 0.5 | -7.85 | -7.85 | 0.018 / 0.0459 | 0.0167 / 0.00741 | 0 | 0 | 1 |
| stage1_seed4 | off | 0 |  | 1000 | 0 | 2 | 0.831 | 0.521 | -7.69 | -7.69 | 0.0295 / 0.0344 | 0.0259 / 0.00741 | 0 | 0 | 2 |

## The family pass rule

Each cell: the mean over the seeds, then how many seeds hold (of 5); x: the mean does not hold. A criterion holds for the family when the mean holds and at least 4 seeds do.

| family | mechanism | m_park | timing | eligible | stopped | violations | primary vs rule2 | primary vs rule2 same contract | success | passes | note |
|---|---|---|---|---|---|---|---|---|---|---|---|
| stage1 | P-A | 0 |  | yes | 0.2 (5/5) | 1.2 (5/5) | -6.9 (5/5) | -6.93 (5/5) | -0.0141 (5/5) | yes |  |
| stage1 | P0 | 0 |  | yes | 0.2 (5/5) | 1.2 (5/5) | -6.9 (5/5) | -6.9 (5/5) | -0.0134 (5/5) | yes |  |
| stage1 | off | 0 |  | yes | 0.2 (5/5) | 1.4 (5/5) | -7.12 (5/5) | -7.12 (5/5) | -0.00131 (5/5) | yes |  |

## Confirmation readings (R021)

The frozen method: stage1 under P-A at m_park 0.

- Claim 1, the family pass rule: passes; stopped 0.2 (5/5); violations 1.2 (5/5); primary vs rule2 -6.9 (5/5); primary vs rule2 same contract -6.93 (5/5); success -0.0141 (5/5).
- A1 against rule2 under the same contract: mean -6.93 s [-6.37, -7.31, -6.45, -6.65, -7.89], 5/5 at most -2 s: holds.
- A1 against rule3 under the same contract: mean -4.25 s [-3.7, -4.62, -3.74, -3.98, -5.18], 5/5 at most -2 s: holds.
- A1 against rule4 under the same contract: mean -4.49 s [-3.92, -4.87, -3.99, -4.23, -5.43], 5/5 at most -2 s: holds.
- A3: P0 passes the family pass rule; mean violation episodes P0 1.2, P-A 1.2, rule version 2 as it is 6.
- Robust (Stage 1b's rules against rule version 2 as it is): rule 1 (primary vs rule2) mean -6.9, 5/5, holds; rule 2 (success) mean -0.0141, 5/5, holds; rule 3 (stopped) mean 0.2, 5/5, holds: robust.

## Selection

```json
{
  "set": "C",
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
        "stopped": 0.2,
        "violations": 1.2,
        "primary vs rule2": -6.896932030402795,
        "primary vs rule2 same contract": -6.932456145567163,
        "success": -0.014098360655737751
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
          -6.368122270742358,
          -7.309565217391304,
          -6.44671772428884,
          -6.651511879049676,
          -7.886363636363637
        ],
        "mean": -6.932456145567163,
        "quorum": 5,
        "holds": true
      },
      "rule3": {
        "seeds": [
          -3.699562363238512,
          -4.624727668845316,
          -3.7423245614035086,
          -3.983008658008658,
          -5.182321041214751
        ],
        "mean": -4.246388858542149,
        "quorum": 5,
        "holds": true
      },
      "rule4": {
        "seeds": [
          -3.9159737417943106,
          -4.870152505446623,
          -3.9893640350877195,
          -4.226839826839827,
          -5.426681127982646
        ],
        "mean": -4.485802247430225,
        "quorum": 5,
        "holds": true
      }
    },
    "a3": {
      "p0_passes": true,
      "p0_reason": "",
      "p0_mean_violations": 1.2,
      "p_a_mean_violations": 1.2,
      "rule2_violations": 6
    },
    "robust": {
      "rules": {
        "rule 1": {
          "criterion": "primary vs rule2",
          "mean": -6.896932030402795,
          "quorum": 5,
          "holds": true
        },
        "rule 2": {
          "criterion": "success",
          "mean": -0.014098360655737751,
          "quorum": 5,
          "holds": true
        },
        "rule 3": {
          "criterion": "stopped",
          "mean": 0.2,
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

