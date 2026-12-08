# R049 addendum (2026-12-08): four changes to the figures after their first commit

`R049_FIGURES_NOTE.md` is checksummed and left as written. The figures were first committed in
`98daaab`; a review then found the points below, and the scripts and outputs were regenerated.
`R049_FIGURES.sha256` lists the files as they now stand. No input changed and nothing was
played.

1. **A seventh outcome word, "not passed".** The note's list had no word for the calibration's
   correction (R011b), and the first Figure 1 printed "failed" for it. The record's word is
   "not passed" (`R043_CLOSING_NOTE.md` section 1), so Figure 1 now prints that.
2. **The Part B row of Figure 1** said only that the bar was met for one policy seed and one
   turning person. `R046_WRITING_PROTOCOL.md` does not allow ledger sentence 5 without
   sentences 6 and 10, so the row now also says that the difference is carried by one turning
   person and that the second transfer statement is the same comparison.
3. **The selection row of Figure 1** called the policy "frozen" one row before the freeze. It
   now says "the stage1 policy".
4. **The footer of Figure 2** said that "only" the two "all persons" values against rule 2
   were pre-stated. I did not check whether the frozen note pre-states any reading against
   rules 3 and 4, so the footer now says what the ledger says: those two values are the
   pre-stated primary (ledger sentences 1 and 2).

Also: the note promised that the checksum file would say which hash is the reproducible one.
A checksum file cannot carry prose, so the statement is here and in the tracker's row R049.
Both PNGs came out byte for byte the same on a second run on this machine (matplotlib 3.5.1,
DejaVu Sans). On another machine the two `.tsv` files, which hold exactly the values and labels
drawn, are the reproducible record.
