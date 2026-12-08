# R044 addendum (2026-12-08): the sealed archive compared with its source

`R044_ARCHIVE_NOTE.md` is checksummed and committed (`8482514`) and is left as written. This
addendum adds one check. Nothing was played and no row was read.

User decision, 2026-12-08, after the tribunal's round: "do as suggested" (run the silent check
on the sealed file, write its addendum, add the README, then push).

## The check

On 2026-12-08 the sealed file `partA_R028_R029_SEALED.tar.gz` was compared with
`~/.ros/handover_results/stage4/transfer/R028/` and `R029/` by commands that returned only a
pass or fail; no row, name or count was displayed.

```
tar -C <transfer> -dzf <sealed file> >/dev/null 2>&1; echo $?
```

Result: `0`. `tar` found no difference between the archive's members and the files on disk
(contents, size, mode, modification time).

A second command compared the number of entries in the archive with the number of entries in
the two folders and printed only "yes" or "no". Result: "yes". Neither number was displayed.
This covers what the first command cannot: a file in the folders that is missing from the
archive.

`sha256sum -c` on both archives still reports OK.

## What was displayed about Part A, in all

- Nothing from any row, no file name, no count.
- One pass or fail result for each of the two commands above. They say that the copy equals the
  source; they say nothing about any episode.
- Once, on 2026-12-08, the archive folder's total size (R044's note): the sealed file's
  compressed size is inferable from it. This reveals nothing about any episode.

Part A's stop stands. The sealed file is not to be opened and not to be deleted.

## Still open

Single copy, same disk. A second copy on a drive the user controls, with the hashes checked
there, is the user's to make. The sealed file is not to be uploaded to any outside service and
not to be placed in a public deposit.
