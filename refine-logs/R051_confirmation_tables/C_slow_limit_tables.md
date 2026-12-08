# Stage 4 on set C_slow_limit, in the kinematic simulator

15 runs. Every number is in the kinematic simulator. A P-M or P-AM number selects the monitor candidate for Gazebo and is never a claim (amendment of 2026-12-05). The rules are R014_PRESTATED.md's.

Margin eligibility: the monitor needs m_park >= dc_G0_max + 0.02 m, dc_G0_max = 0.009 m (the 36 Gazebo withdrawals of the driver after plan item 31; G0 and G0b failed, G0b's episode 4 is the deviation D1's). Reported only: the monitor candidate under G0's own 0.0195 m (the driver before item 31), under which only 0.07 m is eligible.

## Runs

| decider | mechanism | m_park | timing | n | stopped | violation ep. | success on feasible | deliveries / all | primary vs rule2 (s) | primary vs rule2 same contract (s) | only mine / only rule2, feasible | the same, hand extends | withdrawals / ep. | withdrawals, no turn | violation ep., turning |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| rule2 | P-A | 0 |  | 1000 | 2 | 4 | 0.834 | 0.527 | 0 |  | 0 / 0 | 0 / 0 | 0 | 0 | 4 |
| rule2 | P0 | 0 |  | 1000 | 2 | 4 | 0.834 | 0.527 | 0 |  | 0 / 0 | 0 / 0 | 0 | 0 | 4 |
| rule2 | off | 0 |  | 1000 | 2 | 4 | 0.834 | 0.527 | 0 |  |  |  | 0 | 0 | 4 |
| rule3 | P-A | 0 |  | 1000 | 3 | 5 | 0.81 | 0.507 | 0.0959 | 0.0959 | 0 / 0.0246 | 0 / 0.0222 | 0 | 0 | 5 |
| rule4 | P-A | 0 |  | 1000 | 2 | 4 | 0.818 | 0.516 | 0.138 | 0.138 | 0 / 0.0164 | 0 / 0.0185 | 0 | 0 | 4 |
| stage1_seed0 | P-A | 0 |  | 1000 | 0 | 0 | 0.811 | 0.51 | -2.95 | -2.95 | 0.0361 / 0.0607 | 0.0185 / 0.0407 | 0 | 0 | 0 |
| stage1_seed0 | P0 | 0 |  | 1000 | 0 | 0 | 0.811 | 0.51 | -2.96 | -2.96 | 0.0361 / 0.0607 | 0.0185 / 0.0407 | 0 | 0 | 0 |
| stage1_seed1 | P-A | 0 |  | 1000 | 0 | 0 | 0.739 | 0.464 | -2.57 | -2.57 | 0.0213 / 0.118 (q) | 0.013 / 0.104 (q) | 0 | 0 | 0 |
| stage1_seed1 | P0 | 0 |  | 1000 | 0 | 0 | 0.743 | 0.466 | -2.57 | -2.57 | 0.0246 / 0.118 (q) | 0.0167 / 0.104 (q) | 0 | 0 | 0 |
| stage1_seed2 | P-A | 0 |  | 1000 | 0 | 0 | 0.807 | 0.494 | -3.49 | -3.49 | 0.018 / 0.0475 | 0.0185 / 0.0241 | 0 | 0 | 0 |
| stage1_seed2 | P0 | 0 |  | 1000 | 0 | 0 | 0.807 | 0.494 | -3.49 | -3.49 | 0.018 / 0.0475 | 0.0185 / 0.0241 | 0 | 0 | 0 |
| stage1_seed3 | P-A | 0 |  | 1000 | 0 | 0 | 0.82 | 0.512 | -4.01 | -4.01 | 0.0246 / 0.041 | 0.0148 / 0.0185 | 0 | 0 | 0 |
| stage1_seed3 | P0 | 0 |  | 1000 | 0 | 0 | 0.82 | 0.512 | -4.01 | -4.01 | 0.0246 / 0.041 | 0.0148 / 0.0185 | 0 | 0 | 0 |
| stage1_seed4 | P-A | 0 |  | 1000 | 0 | 0 | 0.748 | 0.461 | -5.97 | -5.97 | 0.0197 / 0.108 (q) | 0.0185 / 0.0778 (q) | 0 | 0 | 0 |
| stage1_seed4 | P0 | 0 |  | 1000 | 0 | 0 | 0.748 | 0.461 | -5.97 | -5.97 | 0.0197 / 0.108 (q) | 0.0185 / 0.0778 (q) | 0 | 0 | 0 |

## The family pass rule

Each cell: the mean over the seeds, then how many seeds hold (of 5); x: the mean does not hold. A criterion holds for the family when the mean holds and at least 4 seeds do.

| family | mechanism | m_park | timing | eligible | stopped | violations | primary vs rule2 | primary vs rule2 same contract | success | passes | note |
|---|---|---|---|---|---|---|---|---|---|---|---|
| stage1 | P-A | 0 |  | yes | 0 (5/5) | 0 (5/5) | -3.8 (5/5) | -3.8 (5/5) | -0.0495 (5/5) | yes |  |
| stage1 | P0 | 0 |  | yes | 0 (5/5) | 0 (5/5) | -3.8 (5/5) | -3.8 (5/5) | -0.0489 (5/5) | yes |  |

## Confirmation readings (R021)

The frozen method: stage1 under P-A at m_park 0.

- Claim 1, the family pass rule: passes; stopped 0 (5/5); violations 0 (5/5); primary vs rule2 -3.8 (5/5); primary vs rule2 same contract -3.8 (5/5); success -0.0495 (5/5).
- A1 against rule2 under the same contract: mean -3.8 s [-2.95, -2.57, -3.49, -4.01, -5.97], 5/5 at most -2 s: holds.
- A1 against rule3 under the same contract: mean -3.11 s [-2.39, -1.9, -2.84, -3.55, -4.89], 4/5 at most -2 s: holds.
- A1 against rule4 under the same contract: mean -3.19 s [-2.44, -1.95, -3, -3.55, -5], 4/5 at most -2 s: holds.
- A3: P0 passes the family pass rule; mean violation episodes P0 0, P-A 0, rule version 2 as it is 4.
- Robust (Stage 1b's rules against rule version 2 as it is): rule 1 (primary vs rule2) mean -3.8, 5/5, holds; rule 2 (success) mean -0.0495, 5/5, holds; rule 3 (stopped) mean 0, 5/5, holds: robust.

## Selection

```json
{
  "set": "C_slow_limit",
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
        "primary vs rule2": -3.7974019931455407,
        "primary vs rule2 same contract": -3.7974019931455407,
        "success": -0.04950819672131142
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
          -2.954391891891892,
          -2.5701219512195124,
          -3.4862030905077264,
          -4.009429824561403,
          -5.96686320754717
        ],
        "mean": -3.7974019931455407,
        "quorum": 5,
        "holds": true
      },
      "rule3": {
        "seeds": [
          -2.3872979214780603,
          -1.9004962779156327,
          -2.8441043083900226,
          -3.54719730941704,
          -4.894673123486683
        ],
        "mean": -3.1147537881374876,
        "quorum": 4,
        "holds": true
      },
      "rule4": {
        "seeds": [
          -2.4445852534562214,
          -1.9486352357320098,
          -2.997629796839729,
          -3.54719730941704,
          -4.9955314009661835
        ],
        "mean": -3.186715799282237,
        "quorum": 4,
        "holds": true
      }
    },
    "a3": {
      "p0_passes": true,
      "p0_reason": "",
      "p0_mean_violations": 0.0,
      "p_a_mean_violations": 0.0,
      "rule2_violations": 4
    },
    "robust": {
      "rules": {
        "rule 1": {
          "criterion": "primary vs rule2",
          "mean": -3.7974019931455407,
          "quorum": 5,
          "holds": true
        },
        "rule 2": {
          "criterion": "success",
          "mean": -0.04950819672131142,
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

