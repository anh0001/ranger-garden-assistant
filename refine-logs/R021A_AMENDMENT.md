# R021a: the answers to R021's questions, and five more runs, pre-stated before C

Written 2026-12-06, after R021 (`R021_FROZEN.md`, commit d67e8e6) and before any run on C,
C_turn or C's held-out sets. The only plays of C and C_turn so far are the test incident's
(R014, item 5). Its checksum is in `R021A_AMENDMENT.sha256`. R014, R021 and their checksums
are not edited; where this note differs from them, this note says so. Everything in the
kinematic simulator [kin].

## Whose choices these are

- The user's message of 2026-12-06, verbatim: "Use the advisor to answer in complete then
  continue experiments again".
- **The answers below are the advisor's, under that delegation. They are not the user's
  words.**
- A round-table discussed the questions first (party mode, four voices). Its views were
  advice; where the answers follow it, that is said.
- Every choice here is written before the data it governs. Nothing of C, C_turn or the
  held-out sets has been played or read.

## The answers to R021's questions

1. **The method: C is opened as frozen** (`stage1`, P-A, `m_park` 0; R021's 15 runs per set
   and its readings, unchanged).
   - Claim 1 is never written without A3's reading in the same sentence.
   - **Added: `stage1` as it is (contract off), seeds 0 to 4, on C and on C_turn only** (10
     runs). Reported only. They change none of Claim 1, A1 and A3. The reason: on D `stage1`
     passed the family pass rule without any contract, and the protocol traded 0.8 `stopped`
     for 0.4 more violation episodes and 0.016 success (D's tables: off 0.8 / 1.4 / +0.0087;
     P0 and P-A at 0: 0 / 1.8 / −0.00725). R021's 15 runs cannot show that trade on C.
   - **Their reading, per set (C, C_turn), written now for every case:**
     - `stage1` as it is passes the family pass rule there: "the protocol is not shown to be
       needed on <set>".
     - It fails there and P0 passes: "the protocol is what brings it under on <set>".
     - It fails there and P0 fails too: no reading of the protocol; Claim 1's and A3's
       readings stand alone.
2. **"Once": C and C_turn count as opened once after the freeze, with the same seeds.**
   - The test incident (R014, item 5: episode 0 of C and C_turn, 4 plays per set, under rule
     version 2 with P-M and P-AM, nothing of the outcomes seen, rows deleted unread) is
     written wherever "once" appears.
   - "Never played" is never written of C or C_turn.
   - The round-table asked for this to be the user's own sentence. The user delegated it
     instead, so it stands as the advisor's ruling under that delegation.
3. **M7:**
   - **A Claim 1 fail closes M7.** No monitor-only M7 follows it.
     - The plan's M6 row, written before D, reads "a fail here is final for this proposal".
     - Item 38 (C+D) says where monitor claims may come from (M7 alone), not that M7
       survives a fail.
     - The round-table was split on this: one voice for a monitor-only M7, one against, one
       for deciding now either way, one for following only a fail on C_turn alone.
   - **M7 carries the method and the monitor candidate beside it.**
     - The row of rule version 2 under P-A stays. Its identity with rule version 2 as it is
       in [kin] on D does not show identity in Gazebo.
     - M7's size is restated in R026 from the plan's per-decider counts.
   - **C2's wording for the monitor:**
     - "Recovered" means returned, and then delivered, in an episode where the person did
       turn.
     - A withdrawal in an episode without a turn is reported as a false alarm.
     - The [kin] count is written beside C2: the candidate's withdrawals in D's 250
       episodes without a turn, 21 at `m_park` 0.03 and 22 at 0.07 (seed 0, nominal timing).
   - **A reach-triggered turn time: yes**, if the Gazebo person proxy supports it without new
     driver code. This is checked in R026, before any Gazebo episode. If it would need new
     code, the six turn times of R014 stay, and the limit is stated.
4. **`dc_G0_max`: G0's own numbers bind** (0.0117 to 0.0195 m; R014 says the cause of the
   difference to G0b is not established, one run per cell). Only `m_park` 0.07 is eligible.
   - The monitor candidate is `stage1`, P-AM, `m_park` 0.07, the weights of seed 0
     (`selection.json`, `monitor_candidate_under_g0_dc`).
   - It is not played on C. It goes to M7 only if Claim 1 holds.
5. **The old trigger's delay: each spec's own draw, U(0.5, 3.0) s, as frozen in R021.**
   - The plan's "1.0 s" is the person proxy's default in Gazebo, not the training law.
   - C_old_trigger is reported only.
6. **15 runs per set**, on all six sets (R021).
7. **This note is committed locally before C.** No push.

## The five runs per set, exactly

- **Where:** in the same roots as R021's runs, at `<root>/<set>/stage1_seed<k>/off`.
  - The tables tool reads them unchanged and shows them as the row "stage1, off" of the
    family pass rule table.
  - Checked on a copy of D's runs (R021's 15 plus the five `off` runs): the confirmation
    record and the section "Confirmation readings (R021)" are byte-identical with and
    without the five runs. The `off` row reads 0.8 / 1.4 / −10.6 / −10.6 / 0.0087 and
    passes, as in D's tables.
- **How:** the batch tool directly, with the arguments the grid tool gives an `off` run.
  - The grid tool cannot play them on a confirmation set: `--confirmation` refuses
    `--deciders`, and `--deciders stage1` would play P-M and P-AM.
  - No code is changed.
  - For k in 0 to 4, set C or C_turn:
    `python3 src/ranger_sim/tools/run_handover_sim_batch.py --set <set> --decisions
    policy:/home/anhar/.ros/handover_results/stage1/train/seed<k>/policy.npz --mechanism off
    --m-park 0 --jobs 48 --out /home/anhar/.ros/handover_results/stage4/confirmation/<set>/stage1_seed<k>/off
    --label stage1_seed<k> --open-confirmation`

## Order, play and reading

- **Before the first play** (done for this note):
  - The seven code files R021 names and the five weights equal R021's sha256, at HEAD
    de2321b (R021's code, two documentation commits later).
  - `--list` gives 15 runs on each of the six sets.
- **The play:** one detached script.
  - First R021's commands, in R021's order (C, C_turn, C_fast, C_slow, C_slow_limit,
    C_old_trigger); then the 10 runs above.
  - Nothing under `src/ranger_sim` is edited while it runs.
- **Reading:** no table is rendered and no row is opened until all 100 `run.json` exist.
- **A crashed run:** R021's rule, unchanged (its unread rows are deleted and it is re-run
  whole). It is reported.
- **The readings:** R021's commands and rules, unchanged, plus the five runs' reading
  above.

## After C

- **Claim 1 holds:** R026 is written and checksummed before any Gazebo episode, and it is
  confirmed that no real base is bridged.
- **Claim 1 fails:** M7 does not follow. The result is reported and the run stops.
- **A result the written readings do not cover:** a stop, reported to the user.
