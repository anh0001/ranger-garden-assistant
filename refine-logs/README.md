# `refine-logs/`: the research record of the handover study (Stage 4)

Written 2026-12-08, after the experiments, as a guide for a reader who lands here first. It
changes no result and no reading. Where it and a dated note differ, the note is the record.

## What this is

The dated record of a robot-to-human handover study: a learned policy that chooses where the
robot stands, and a "commitment contract" built around it. **Everything here is simulation
with a scripted person.** No physical robot and no human participant took part. No paper
exists yet.

Two simulators are used: a kinematic one, written `[kin]`, and Gazebo, written `[gz]`.

## How to read the files

- **Pre-stated notes** were written, checksummed and committed before the readings they
  govern: `G0_PRESTATED`, `G0B_PRESTATED`, `G0B_DEVIATION_D1`, `R010A_PRESTATED`,
  `R011B_PRESTATED`, `R014_PRESTATED`, `R021_FROZEN`, `R021A_AMENDMENT`, `R026_PRESTATED`,
  `R026_FOLLOWUP`. Each discloses its own exceptions, and two matter to a reader:
  `R010A_PRESTATED` says its calibration check was not blind, and `R014_PRESTATED` discloses a
  test incident that played episode 0 of the sets before they were opened (taken up again in
  `R021_FROZEN` and `R021A_AMENDMENT`).
- **Dated notes written after results** are also checksummed: `R040_NOTE`, `R042_NOTE`,
  `R043_CLOSING_NOTE`, `R044_ARCHIVE_NOTE`, `R045_ARCHIVE_NOTE`, and the addenda of R043 and
  R044. What they report is descriptive or post hoc, and they say so.
- **`R046_WRITING_PROTOCOL.md`** (checksummed) fixes the rules for any text written from this
  record: every number from the claims ledger with its kind, figures only by committed script,
  new analysis only as dated post hoc notes, and an audit by a reader who did not write the
  text before anything is released as a paper.
- **A file with a `.sha256` beside it is never edited.** A correction is a new dated file.
  `R040_NOTE.sha256` does not verify with `sha256sum -c` as written; `R042_NOTE.md` explains
  why and carries the working check.
- **Working documents** have no checksum: the plan, the tracker (`EXPERIMENT_TRACKER.md`), the
  proposal and review rounds, and these two:
  - `R041_PRESTATED_DRAFT.md` is a draft that was never frozen and never run. See
    `R042_NOTE.md`.
  - `METHODS_NOTE_OUTLINE.md` is the outline of a methods note, written under
    `R046_WRITING_PROTOCOL.md`. It is an outline only: no text and no new analysis.
- **For that note** (all checksummed): `R039_ADDENDUM_2026-12-08.md` and
  `R050_SECTION3_SOURCES.md` say which works may be cited and for what;
  `R049_FIGURES_NOTE.md`, its addendum and `R049_FIGURES.sha256` cover the two figures and
  the scripts that draw them (`R049_fig1_protocol.py`, `R049_fig2_bands.py`).
- **The project was not pre-registered.** Nothing was lodged with a registry or a third party.
  `R050_SECTION3_SOURCES.md` section 6 records what reached the public remote and when: the
  notes governing the confirmation and the Gazebo transfer were public only after their runs.
  - `R039_CITATION_CHECK.md` is an unedited, partial citation check. Cite nothing on its word
    alone: `R039_ADDENDUM_2026-12-08.md` (checksummed) says which works a text may cite, in
    which copy each was read, and which are not used.

## What failed or stopped

These are results and stay in the record.

- The scripted withdrawal gates G0 and G0b failed. One missing episode was later met under a
  named deviation (D1); G0b stays failed.
- The kinematic calibration of the withdrawal failed, and its correction did not pass. There is
  no `[kin]` claim about the withdrawal.
- Part A of the Gazebo comparison was stopped by its own pre-stated rule (too many void
  episodes in one run) before anything was read. Two of its runs, R028 and R029, are unread
  and sealed (`R044_ARCHIVE_NOTE.md`); its third, R027, is shared with Part B and was read
  there.
- R041 (a check of the turn's direction) was not run: the scene cannot hold the case it needs
  (`R042_NOTE.md`).

## What the study did and did not show

- The learned policy met the pre-stated pass rule against one hand-written rule (rule 2) in
  `[kin]`, on five seeds.
- **The commitment contract was not shown to be needed.** The policy passes without it. Its
  monitor made no request in the Gazebo transfer runs that were read.
- **"Transfers in full" is a pre-stated label for meeting a numeric bar, not a description.**
  It refers to one policy seed against one hand-written rule in Gazebo, and most of the
  difference comes from the turning episodes of one person configuration with one turn size.
- **The primary measure is seconds outside a 70-degree geometric limit.** The limit comes from
  a conversation study with nine seated participants and no handover. It is not a measure of
  comfort, visibility or preference. The policy's gain in it is about equal to its gain in
  delivery time: the policy delivers sooner, standing more to the person's side.
- The gain is concentrated at low initial facings, is absent at high ones, and in one band the
  policy is worse than two of the rules. Whether it depends on the side the person turns to
  was not tested and cannot be tested in this scene.

## Before quoting any number

Start from the claims ledger in `R043_CLOSING_NOTE.md`, read with `R043_ADDENDUM.md`. Each
sentence there is marked confirmatory, amendment, post hoc or limit, with the run it rests on,
and the note lists what must not be said.

## The raw results

They are not in this repository. `R044_ARCHIVE_NOTE.md` and `R044_ADDENDUM.md` give the
Stage 4 archives' checksums and a per-file listing (`R044_ARCHIVE_FILES.sha256`).
`R045_ARCHIVE_NOTE.md` does the same for the results outside `stage4/` (the gate, calibration
and dry-run folders, and stages 0 to 3).
