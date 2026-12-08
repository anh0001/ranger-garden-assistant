# R044 (2026-12-08): archive of Stage 4's raw results

Status: a dated note. Nothing was played. No row of any run was read for it.

User decision, 2026-12-08, after the tribunal's round on the open decisions: "do as suggested"
(make the two archives as described; commit the two BMad lines of `.gitignore`).

## What was made

Made on 2026-12-08 on this machine from `~/.ros/handover_results/stage4`, after checking that
no process was writing there and that no file outside the two sealed folders had changed in
the last 30 minutes. Folder: `~/archives/ranger-handover-stage4-20261208/`. Both archives are
read-only files.

| File | What it holds | sha256 |
|---|---|---|
| `stage4_without_R028_R029.tar.gz` (31 MB) | all of `stage4/` except `transfer/R028/` and `transfer/R029/`: 2202 files | `5470da9763d8227ac2129a6d29f96e346f74790d8dd851c79fd8c4b5fcac1001` |
| `partA_R028_R029_SEALED.tar.gz` | `transfer/R028/` and `transfer/R029/` only | `a74fa95b7cbce0dde3d4e345229599caa7c89000ec734b509c10cc648fc3b16d` |

In this repository:

- `R044_ARCHIVES.sha256`: the two lines above, as `sha256sum` wrote them. Verify with
  `cd ~/archives/ranger-handover-stage4-20261208 && sha256sum -c <repo>/refine-logs/R044_ARCHIVES.sha256`.
- `R044_ARCHIVE_FILES.sha256`: one sha256 per file of the first archive (2202 lines), with
  paths relative to `~/.ros/handover_results`. Verify the live folder with
  `cd ~/.ros/handover_results && sha256sum -c --quiet <repo>/refine-logs/R044_ARCHIVE_FILES.sha256`.

Checks made on the first archive: it has 2202 file members, the listing has 2202 lines, it has
no member under `transfer/R028` or `transfer/R029`, and a copy extracted to a temporary folder
matched the listing on every file.

## The sealed archive

R028 and R029 were archived unread on 2026-12-08 as one sealed file, sha256
`a74fa95b7cbce0dde3d4e345229599caa7c89000ec734b509c10cc648fc3b16d`; no row, file listing or
count was displayed; Part A's stop stands and the archive is not to be opened.

How it was made: `tar` without a verbose flag and with its messages discarded, then a
compression integrity test (`gzip -t`), then `sha256sum` on the file. No per-file listing of it
exists, and its size is not recorded here. The command read the bytes of the two folders; it
displayed nothing from them. One thing was displayed afterwards: a directory listing of the
archive folder printed the folder's total size, from which the sealed file's compressed size
can be worked out (a few megabytes). The folders themselves stay where they were, untouched.

The sealed file is never to be deleted: the unread data is the evidence that the stop was kept.

## Limits

- **Single copy, same disk.** Both archives are on the same disk as the results they copy. This
  protects against a careless delete, not against losing the disk. A second copy on another
  drive or a remote store, with the same hashes checked, is still to be made; that is the
  user's to provide.
- **Stage 4 only.** The other stages' results (about 2.7 GB in all under
  `~/.ros/handover_results`) are not archived.
- **Compression is not reproducible.** Making the archive again gives a different archive hash;
  the per-file listing is the stable record.

## Also done under the same decision

`.gitignore`: only the two BMad lines (`_bmad/`, `_bmad-output/`) were committed (`09e4974`).
The lines `.claude/`, `docs/` and `.aris/` stay uncommitted in the working tree, as does
`CLAUDE.md`. Nothing is pushed.
