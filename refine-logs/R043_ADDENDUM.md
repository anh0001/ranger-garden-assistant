# R043 addendum (2026-12-08): four corrections to the closing note

`R043_CLOSING_NOTE.md` is checksummed and committed (`a18c1ca`) and is left as written. This
addendum corrects it. Where the two differ, this addendum is the record. Nothing was played.

## 1. Ledger sentence 15 was too wide

As written: "The policy re-chooses on set C without losing delivery time."

`R043_rechoices.md` supports that only for a static person. Corrected sentence 15:

> At initial facings under 30 degrees with a static person, the policy's delivered rows with one
> or two re-choices have the same delivery window as its rows with none (27.1 s and 28.0 s
> against 27.3 s, set C). With a positive turn its rows with one re-choice are longer: 35.3 s
> against 27.5 s on C, and 33.6 s against 27.8 s on C_turn; its rows with two re-choices are
> 31.2 s and 27.7 s. [kin], post hoc, five seeds pooled, no criterion.

The closing note's section 3 heading "On set C the policy re-chooses, and its delivery is not
longer for it" has the same scope: static person only. Its last bullet stands. The cause of the
re-choices is still not known.

## 2. Three runs sat under a label that misstates them

In section 1 of the closing note, read these rows as follows:

| Run | Status |
|---|---|
| R009 (interruption checks, episodes 12 to 15 of the G0 runs) | done: all four checks met on both routes. G0 itself failed (R007, R008) |
| R010a (the calibration's pre-stated note) | done: a note, not a result. The calibration it governs failed (R011) |
| R036 (the 12 withdrawal cells, repetition 1) | done: 12 of 12 withdrawn at the first attempt; not a gate, in neither fit nor check. R011b is the run that did not pass |

## 3. Ledger sentence 5 omitted its scope

Add to sentence 5: the Gazebo result is for one policy seed (`stage1_seed0`), one repetition
set of 58 keys, and one turning person.

## 4. The test command, as it ran

Section 5 printed the two `source` lines as unconditional. What ran was:

```
source /opt/ros/humble/setup.bash; [ -f install/setup.bash ] && source install/setup.bash
python3 -m pytest src/ranger_sim/test/test_pick_place_scenes.py -v -p no:cacheprovider
```

`install/setup.bash` exists (dated 2026-12-03), so both were sourced. pytest 8.4.2, Python
3.10.12, 59 collected, 59 passed (`R043_tests.txt`).
