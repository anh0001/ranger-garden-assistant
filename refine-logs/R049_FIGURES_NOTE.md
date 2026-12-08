# R049 (2026-12-08): the two figures, their inputs and their rules, fixed before any script

Written under `R046_WRITING_PROTOCOL.md`, rule 2, and committed before the scripts exist.
Nothing is played. No file under `~/.ros/handover_results` is read by either script, so the
folders `transfer/R028/` and `transfer/R029/` and the sealed archive are out of reach by
construction.

## Figure 1: the protocol in order

- **Input:** no data file. The steps, their runs and their outcomes are constants in the
  script, copied from `R043_CLOSING_NOTE.md` section 1 as relabelled by `R043_ADDENDUM.md`
  section 2, and from `R042_NOTE.md` for R041. The script says so in its header.
- **Form:** an ordered list from top to bottom, one row per step: G0, G0b, deviation D1, the
  calibration, its correction, selection on D, the freeze, the confirmation (C, C_turn, three
  bands), Part A, Part B, R041. Each row carries a marker and a printed outcome word: passed,
  done (a step with no gate), failed, met under a deviation, stopped before reading, not
  exercised, not run. A third column says what the
  step removed from the claims, in the ledger's words.
- **No date axis.** The order is the order of the tracker. The figure claims no dates.
- **No result number** appears in it.

## Figure 2: the comparison by initial-facing band, `[kin]`, five seeds

- **Input:** `R042_descriptive.md` only, SHA-256
  `24ab4b1f97ccdbd3bbff530e31a5efdc40b1db26ee795c62d85af39b35c71232` (the value in
  `R042_NOTE.sha256`). The script computes the file's hash first and stops if it differs.
- **Rows read:** the six tables under the two headings "[kin] C" and "[kin] C_turn", each
  "against rule 2 as it is", "against rule 3, P-A" and "against rule 4, P-A".
- **Columns read:** initial facing, sign, pairs per seed, the two "difference (s)" columns
  (time outside the limit; delivery window), and "share outside, policy / ref".
- **Nothing is recomputed from raw rows.** The only arithmetic is the mean of the five
  "pairs per seed" counts, printed as the row's n.
- **Form:** small panels, one row of panels per set (C, C_turn). In each, one line per band.
  - Panel a: difference in time outside the limit, policy minus reference, one marker per
    reference (rule 2 as it is; rule 3 under P-A; rule 4 under P-A). The "all" row against
    rule 2 is the locked primary (ledger sentences 1 and 2) and is marked pre-stated.
  - Panel b: the same for the delivery window.
  - Panel c: share of the delivery outside the limit, the policy against rule 2 only.
- **Labels the figure must carry:** "[kin], five seeds, mean of seeds, pairs both deciders
  delivered"; "by-band split, delivery window and share: post hoc, descriptive, no criterion";
  "negative = policy shorter"; the measure named "time outside the ±70° limit", with no word
  about comfort, visibility or preference.
- **Bands with fewer than five pairs per seed** are drawn with hollow markers and their n is
  printed, so that a mean over one pair is not read as a result.
- No Gazebo number appears in either figure.

## Files and hashes

Scripts and outputs live in `refine-logs/` under names beginning `R049_`. For each figure: the
script, a PNG, and a plain-text file of exactly the values and labels drawn. One checksum file,
`R049_FIGURES.sha256`, lists all of them and repeats the input table's hash. If a PNG does not
reproduce byte for byte on another machine, the plain-text file is the reproducible record and
the checksum file says so.

Colours follow a fixed, validated palette (identity by hue and by marker shape together, never
by hue alone); outcome words are always printed beside their markers.
