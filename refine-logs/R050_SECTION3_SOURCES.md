# R050 (2026-12-08): background sources for the outline's section 3 (the protocol)

A separate note, as `R039_ADDENDUM_2026-12-08.md` section 7 requires. It follows the same rules
(`R046_WRITING_PROTOCOL.md`, "Citations"; the addendum's reading of "the publisher's own
record"). Nothing was played and no result row was read.

How it was done: one automated reader ran a bounded, logged search on 2026-12-08 (6 web
queries, 14 requests), downloaded the papers and extracted their text with `pdftotext`. I then
searched the extracted text of the three kept papers for the quotations printed below and found
each, except the one from the journal abstract of Nosek et al., which is marked. Statements
that a paper does not mention something rest on text searches, the reader's and mine.

## 1. What section 3 may cite

| Work | Record checked | Content read | Copy read |
|---|---|---|---|
| Nosek, Ebersole, DeHaven, Mellor. "The preregistration revolution." *Proc. National Academy of Sciences* 115(11):2600-2606, 2018. DOI 10.1073/pnas.1708274114 | Crossref (bibliographic query); the PubMed Central record agrees on volume, issue and pages | full text of the **authors' preprint**; of the journal version only the abstract | OSF preprint, DOI 10.31219/osf.io/2dxu5, SHA-256 `937416ea98b92b0df93cd3ab40fa8edfd6b285d9fdfef152ee277faed33bd783`. 19 manuscript pages (`pdfinfo`). Quotes from the body are the preprint's wording, not the journal's |
| van Miltenburg, van der Lee, Krahmer. "Preregistering NLP research." *Proc. NAACL-HLT 2021*, pp. 613-623. DOI 10.18653/v1/2021.naacl-main.51 | Crossref `/works/<DOI>` | full text (11 pages) | publisher's PDF (ACL Anthology), SHA-256 `c78b2129a3f87874211f70a4131b704fc3f91c27dd17277d3047a68ae50dd0ab` |
| Henderson, Islam, Bachman, Pineau, Precup, Meger. "Deep Reinforcement Learning That Matters." *Proc. AAAI Conference on Artificial Intelligence* 32(1), 2018. DOI 10.1609/aaai.v32i1.11694 | Crossref (bibliographic query). **The record gives no pages**; none are printed | full text | arXiv 1709.06560v3, not the AAAI copy, SHA-256 `0fc34bc1fb56746be58c2a4aa3d65b4b6fd7c732886edff368898ea00273e917` |

## 2. The sentence each supports, and what it does not

**Nosek et al. 2018.** May print: "Pre-registration means fixing the research questions and the
analysis plan before the research outcomes are observed, so that analyses that test predictions
can be told apart from analyses suggested by the data (Nosek et al. 2018)."
- Journal abstract, as the reader copied it from the PubMed Central record (not re-checked by
  me; the preprint's abstract reads "prior to observing"): "define the research questions and
  analysis plan before observing the research outcomes—a process called preregistration."
- Preprint: "Preregistration of an analysis plan is committing to analytic steps without
  advance knowledge of the research outcomes. That commitment is usually accomplished by
  posting the analysis plan to an independent registry".
- Preprint: "Preregistration does not favor prediction over postdiction; its purpose is to
  make clear which is which."
- **Not to be attributed:** that a checksummed commit in a study's own repository is
  pre-registration. The paper describes an independent registry.

**van Miltenburg et al. 2021.** May print: "In a neighbouring empirical field, natural language
processing, pre-registration has been argued for as a way to mark which parts of a study are
confirmatory and which are exploratory (van Miltenburg et al. 2021)."
- "preregistration allows us to distinguish between exploratory and confirmatory research."
- On registries: "These sites provide a time stamp; evidence that you indeed made all the
  relevant decisions before carrying out the study."
- **Not to be attributed:** that the practice is established or common in machine learning,
  reinforcement learning or robotics. The paper is about NLP.

**Henderson et al. 2018.** May print: "In deep reinforcement learning, results vary enough
across random seeds that comparisons need many seeds and a full report of the experimental
setup (Henderson et al. 2018)."
- "the variance between runs is enough to create statistically different distributions just
  from varying random seeds."
- "many trials must be run with different random seeds when comparing performance."
- **Not to be attributed:** pre-registration or a confirmatory/exploratory distinction (neither
  word was found in the text as read; I searched the extracted text for "preregist",
  "pre-regist" and "confirmatory" and found none), or any fixed number of seeds.

## 3. What section 3 must say about this project

These three sources are background only. Set beside them, the record shows where this project
falls short of pre-registration, and the text says so:

- **It was not pre-registered.** Nothing was lodged with a registry or any third party. The
  notes were checksummed and committed in the project's own repository, and their order rests
  on local commit order. The pushes to the public remote do not change that (section 6).
- The term to use is "pre-stated, checksummed and committed before the rows they govern were
  read", with the notes' own exceptions named (one check that was not blind; one test incident
  that played episode 0 of the sets early).
- No sentence says that the practice is new, rare or first in robotics, that the cited authors
  endorse this protocol, or that pre-stating makes the results correct.
- The ledger's kinematic results are means over five trained policies (five training seeds,
  with "5 of 5 seeds" counts) and its Gazebo result is one of those policies; the ledger gives
  no interval estimates. If Henderson et al. is cited, the same paragraph states that.

## 4. Not used

| Work | Why |
|---|---|
| Wagenmakers, Wetzels, Borsboom, van der Maas, Kievit. "An Agenda for Purely Confirmatory Research." *Perspectives on Psychological Science* 7(6):632-638, 2012. DOI 10.1177/1745691612463078 | only the abstract could be read (no open full text found; one host returned 403). An abstract supports no sentence |
| Agarwal, Schwarzer, Castro, Courville, Bellemare. "Deep Reinforcement Learning at the Edge of the Statistical Precipice." *NeurIPS* 34, 2021 | read in full (arXiv 2108.13264v4) but not needed: its recommendations are for aggregate scores over benchmark suites. No DOI was found for it |
| Hofman et al., "Pre-registration for Predictive Modeling" (arXiv 2311.18807); Søgaard et al. (arXiv 2302.10086); the NeurIPS 2020 pre-registration workshop | seen in search results only; venue or existence not confirmed; not opened |

## 5. Search record

Queries, verbatim:

1. `"The preregistration revolution" Nosek Ebersole DeHaven Mellor PNAS PMC full text`
2. `pre-registration machine learning research peer-reviewed "preregistration" predictive modeling Hofman OR "NeurIPS 2020" PMLR workshop proceedings`
3. `Wagenmakers Wetzels Borsboom van der Maas Kievit "An agenda for purely confirmatory research" pdf`
4. `van Miltenburg van der Lee Krahmer "Preregistering NLP research" NAACL 2021 aclanthology`
5. `"purely confirmatory research" Wagenmakers 2012 filetype:pdf "Perspectives on Psychological Science" "exploratory" "torturing the data"`
6. `"Deep Reinforcement Learning at the Edge of the Statistical Precipice" proceedings.neurips.cc 2021 Agarwal Schwarzer Castro Courville Bellemare`

Addresses read: Crossref bibliographic queries for Nosek, Wagenmakers and Henderson;
`api.crossref.org/works/10.18653/v1/2021.naacl-main.51`; the NCBI efetch record for PMC5856500
(metadata and abstract only); `osf.io/2dxu5/download`; `aclanthology.org/2021.naacl-main.51.pdf`;
`arxiv.org/pdf/1709.06560`; `arxiv.org/pdf/2108.13264`; `dare.uva.nl/record/1/376195`;
`api.openalex.org/works/doi:10.1177/1745691612463078`; the NeurIPS proceedings BibTeX file for
Agarwal et al. Failed: the Europe PMC full-text service for PMC5856500 (500); a typeset.io PDF
of Wagenmakers et al. (403). Not tried: the PNAS, SAGE and AAAI pages.

Limits: the search started from titles I supplied and was not systematic; a source on
pre-registration from robotics or reinforcement learning may exist and was not found. No source
here discusses a version-control commit as the means of pre-stating; that link is this
project's own and is not attributed to anyone.

## 6. Correction: what was on the public remote, and when

`R043_CLOSING_NOTE.md` ("Nothing is pushed") and `R044_ARCHIVE_NOTE.md` ("Nothing is pushed")
are inaccurate, and the outline's line "the public push is dated 2026-12-08 and proves nothing
earlier" was too simple. The local reflog of the remote branch records these pushes:

- 2026-12-05 17:52 (+0900), to commit `50f7011`. That commit contains five of the pre-stated
  notes: `G0_PRESTATED`, `G0B_PRESTATED`, `G0B_DEVIATION_D1`, `R010A_PRESTATED` and
  `R011B_PRESTATED` (the gates and the calibration).
- 2026-12-08 09:18 and 12:30. These carried the rest for the first time, including
  `R014_PRESTATED`, `R021_FROZEN`, `R021A_AMENDMENT`, `R026_PRESTATED` and `R026_FOLLOWUP`:
  the notes that govern the selection, the confirmation and the Gazebo transfer reached the
  remote only after their runs.

What this does and does not show: a reflog is a local file, not a third party's record, and I
did not establish whether each of the five earlier notes reached the remote before the run it
governs. The text may say that the order of notes and runs rests on local commit order and
checksums, and that the confirmatory notes were public only after the runs. It may not say
that nothing was public before 2026-12-08.

## 7. Still open

- Nosek et al.: before a body quote is printed, it is checked against the journal text, or the
  citation says "authors' preprint".
- Henderson et al.: page numbers, if the format wants them, from the AAAI record.
