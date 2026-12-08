# R045 (2026-12-08): archive of the results outside `stage4/`

Status: a dated note. Nothing was played. No row of any run was read for it.

User decision, 2026-12-08, after the tribunal's round on what comes next: "ok do as suggested"
(archive the remaining result folders with checksums; tag the pushed head locally; write the
writing-protocol note and the outline).

## Why

R044 archived `~/.ros/handover_results/stage4` only. Stage 4's notes and ledger also rest on
folders beside it: the two gate runs, the deviation, the calibration checks, the spread run and
the dry runs (`stage4_*`), and the earlier stages (Stage 1's weights, Stage 3's rows). Until
now none of those had a hash.

## What was made

Made on 2026-12-08 on this machine from `~/.ros/handover_results`, after checking that no
process was writing there and that no file outside `stage4/` had changed in the last hour.
Folder: `~/archives/ranger-handover-other-stages-20261208/`. Both archives are read-only files.

| File | Top-level entries it holds | Files | sha256 |
|---|---|---|---|
| `stage4_siblings.tar.gz` (6.2 MB) | `stage4_dry`, `stage4_dry2`, `stage4_dry3`, `stage4_dry4`, `stage4_dry_run1_no_scale`, `stage4_g0`, `stage4_g0b`, `stage4_g0b_d1`, `stage4_r010a`, `stage4_r011b`, `stage4_spread_r1` | 314 | `770219e92d2b49b0b0522869eb3cc171a63c9d8fd82ac8d7f35fc86500de6e8f` |
| `stages0to3_and_other.tar.gz` (535 MB) | `baseline`, `baseline_partial_prereview`, `baseline_rerun`, `baseline_startup_turn_bug`, `commit.txt`, `faults`, `faults_rerun`, `faults_run1_trigger_at_start`, `prefix_probe`, `stage0_5`, `stage1`, `stage1b`, `stage2`, `stage2b`, `stage3`, `validation` | 2822 | `42b79fb56181a27803f71b966c593abb39594039807d80a96866ca2334886a09` |

Together with R044's two archives this covers every entry at the top level of
`~/.ros/handover_results` as it stood on 2026-12-08.

In this repository:

- `R045_ARCHIVES.sha256`: the two archive hashes. Verify with
  `cd ~/archives/ranger-handover-other-stages-20261208 && sha256sum -c <repo>/refine-logs/R045_ARCHIVES.sha256`.
- `R045_ARCHIVE_FILES_SIBLINGS.sha256` (314 lines) and `R045_ARCHIVE_FILES_OTHER.sha256`
  (2822 lines): one sha256 per file, paths relative to `~/.ros/handover_results`. Verify the
  live folders with `cd ~/.ros/handover_results && sha256sum -c --quiet <repo>/refine-logs/<file>`.

Checks made on each archive: its number of file members equals its listing's number of lines,
and `tar -d` against the live folders reported no difference.

None of these folders is sealed. Part A's two folders are inside `stage4/transfer/` and are
covered by R044 alone.

## Limits

- **Single copy, same disk**, as R044. A second copy on a drive the user controls is still to
  be made, for this folder and for R044's.
- **Compression is not reproducible.** The per-file listings are the stable record.
- Some of these folders hold runs that the earlier stages' own records mark as invalid or
  superseded (for example the folders named `..._bug`, `..._prereview`, `..._run1_...`). They
  are archived as they are; this note makes no statement about their content.
