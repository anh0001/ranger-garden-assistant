<!-- R039, written 2026-12-08 from a literature check run that day; the text below is the check's report, unedited. Status words (VERIFIED, PARTIALLY VERIFIED) are the check's own and are defined in its first section. -->

# R039: verification of the reviewer's citations, closest prior work, and the 70-degree construct

## Method and limits

Checked on 2026-12-08, by web search and by opening pages. Nothing was written to the repository; PDF text was extracted with `pdftotext` into the session scratchpad only.

**VERIFIED** means I opened a primary record and the bibliographic details matched. In practice a "primary record" was one of: Crossref metadata for the DOI, the arXiv abstract page, PubMed Central, a university repository record, or an author-, course- or institution-hosted PDF. Publisher pages (ACM, IEEE Xplore, AAAI OJS, Taylor & Francis, SAGE, HAL, DBLP) refused automated access. **PARTIALLY VERIFIED** names what is missing. Details that came only from a search snippet or from the repository's earlier notes are labelled as such.

Three limits apply:
- Several pages were read through a summarising fetch tool. A negative such as "the paper does not do X" means "not found in the text as read".
- Only the first 100,000 characters of the Karwowski review were read.
- A search does not establish novelty.

The list of reviewer citations is complete at six. They appear in `refine-logs/round-1-review.md` lines 37-39, 51-53 and 231-236; rounds 2 to 5, `REVIEW_SUMMARY.md` and `FINAL_PROPOSAL.md` name no further work.

## Part 1: the reviewer's citations

| As the reviewer wrote it | Verified reference | Status | What it supports here | Reviewer's use supported? |
|---|---|---|---|---|
| Sutton, Precup and Singh, Between MDPs and Semi-MDPs (1999) | R. S. Sutton, D. Precup, S. Singh. "Between MDPs and semi-MDPs: A framework for temporal abstraction in reinforcement learning." *Artificial Intelligence* 112(1-2):181-211, 1999. DOI 10.1016/S0004-3702(99)00052-1. Peer-reviewed journal. | VERIFIED (Crossref; full text read from a course-hosted copy) | Section 4, "Interrupting options", and Theorem 2 (Interruption): an option may be interrupted before it terminates naturally, and the interrupted policy is no worse. | Yes. The interruption there is the agent's own value comparison (switch when continuing is valued below re-choosing), not an external validity monitor. |
| Fox and Long, PDDL2.1 (2003) | M. Fox, D. Long. "PDDL2.1: An Extension to PDDL for Expressing Temporal Planning Domains." *JAIR* 20:61-124, 2003. DOI 10.1613/jair.1129. Peer-reviewed journal. | VERIFIED (Crossref, JAIR page, JAIR PDF) | Section 5: "Invariant conditions in a durative action are required to hold over an interval that is open at both ends", written with `over all`. The closed interval needs `at start`, `over all` and `at end` together. | Yes, with the open-interval detail. It defines plan semantics, not runtime monitoring. |
| Alshiekh et al., Safe Reinforcement Learning via Shielding, AAAI (2018) | M. Alshiekh, R. Bloem, R. Ehlers, B. Könighofer, S. Niekum, U. Topcu. "Safe Reinforcement Learning via Shielding." *Proc. AAAI Conference on Artificial Intelligence* 32(1), 2018. DOI 10.1609/aaai.v32i1.11797. arXiv 1708.08611. Peer-reviewed conference. | PARTIALLY VERIFIED: pages not verified (Crossref lists none; the AAAI page was blocked) | The shield either offers safe actions before the choice, or "monitors the actions from the learner and corrects them only if" the action would violate the specification. | Yes. The shield is synthesised from a temporal-logic specification; this project's contract is not, so cite it as the general principle. |
| Shields for Safe Reinforcement Learning (2025) | B. Könighofer, R. Bloem, N. Jansen, S. Junges, S. Pranger. "Shields for Safe Reinforcement Learning." *Communications of the ACM* 68(11):80-90, 2025 (published 2025-10-29). DOI 10.1145/3715958. | VERIFIED and identified uniquely by exact title (Crossref; content read from the TU Graz author version; the CACM page returned 403) | "This paper reviews a runtime enforcement method called shielding". It covers pre- and post-shielding, and states that "Shielding depends on a model" and that correctness depends on the model being correct. | Yes. I did not establish whether CACM "Research and Advances" articles are externally refereed. |
| Meng et al., Fast and Comfortable Robot-to-Human Handover for Mobile Cooperation Robot System (2024) | C. Meng, T. Zhang, D. Zhao, T. L. Lam. *Cyborg and Bionic Systems* 5:0120, 2024 (13 Aug 2024). DOI 10.34133/cbsystems.0120. Peer-reviewed journal. | VERIFIED (PubMed Central full text). The reviewer's "ScienceDirect" tag is wrong: the publisher is a Science Partner Journal (spj.science.org). | The end effector is re-posed when the person's hand moves (success tested after one and two hand moves); a 10-participant comfort comparison. In the text as read I found no criterion for the base stopping pose and no handling of the person turning. | Partly. "Adapts to changes in human movement" holds for the hand only. |
| On-The-Go Robot-to-Human Handovers with a Mobile Manipulator, RO-MAN (2022) | K. He, P. Simini, W. P. Chan, D. Kulić, E. Croft, A. Cosgun. *2022 31st IEEE RO-MAN*, pp. 729-734. DOI 10.1109/RO-MAN53752.2022.9900642. arXiv 2203.08423. Peer-reviewed conference. | VERIFIED (Crossref, arXiv, full text) | A reactive controller moves base and arm together while the robot keeps moving; 15 participants seated at a table, approached from their right. Stated limitations: "the assumption that the receiver's position is known", and no detection of the take. | Partly. "Reactive coordinated base-and-arm execution" describes the controller. It does not react to the person. |

The reviewer's sentence at line 240, that "earlier handover work never considers a person changing after a decision" is too broad, is supported only by Meng et al., and only for hand motion. None of the six papers has a person whose facing changes after a base standoff is chosen.

## Part 2: closest prior work

A search does not establish novelty. I found no paper that combines a learned base standoff for robot-to-human handover, a person whose orientation changes, and a commitment monitor. Not finding one is weak evidence.

| Work | Status | Relevance | How this project differs |
|---|---|---|---|
| E. A. Sisbot, A. Clodic, R. Alami, M. Ransan. "Supervision and motion planning for a mobile manipulator interacting with humans." *HRI 2008*, pp. 327-334. DOI 10.1145/1349822.1349865 | VERIFIED (Crossref and LAAS-hosted PDF) | Supervisor that monitors the human at the decision level, plus a handover planner with safety, visibility and arm-comfort costs. | Hand-designed planner and supervisor; no learned decision; no test of whether a learned gain survives invalidation. |
| E. A. Sisbot, L. F. Marin-Urias, R. Alami, T. Siméon. "A Human Aware Mobile Robot Motion Planner." *IEEE T-RO* 23(5):874-883, 2007. DOI 10.1109/TRO.2007.904911 | PARTIALLY VERIFIED (Crossref only; full text not opened) | Navigation planner with safety and visibility criteria (per search snippet). | Fixed costs for the path; no standoff choice by a policy, no commitment. |
| J. Mainprice, M. Gharbi, T. Siméon, R. Alami. "Sharing effort in planning human-robot handover tasks." *RO-MAN 2012*, pp. 764-770. DOI 10.1109/ROMAN.2012.6343844 | PARTIALLY VERIFIED (Crossref; content only as described in Strabala et al. 2013 and search snippets) | Plans the handover location taking the human's mobility into account. | A planner computed once; no learning, no run-time withdrawal. |
| S. Jauhri, J. Peters, G. Chalvatzaki. "Robot Learning of Mobile Manipulation With Reachability Behavior Priors." *IEEE RA-L* 7(3):8399-8406, 2022. DOI 10.1109/LRA.2022.3188109. arXiv 2203.04051 | VERIFIED (Crossref, arXiv abstract) | Reinforcement learning of where to place the base for reaching 6D targets. | No person; the target does not change after the choice. |
| A. Kshirsagar, H. Kress-Gazit, G. Hoffman. "Specifying and Synthesizing Human-Robot Handovers." *IROS 2019*, pp. 5930-5936. DOI 10.1109/IROS40897.2019.8967709 | VERIFIED (Crossref, lab-hosted PDF abstract) | Handover controller synthesised from Signal Temporal Logic, with "formal guarantees on the timing of each of the handover phases". | Synthesised, not learned; concerns arm timing, not base standoff or the person's facing. Robot type not checked. |
| J. Thumm, M. Althoff. "Provably Safe Deep Reinforcement Learning for Robotic Manipulation in Human Environments." *ICRA 2022*, pp. 6344-6350. DOI 10.1109/ICRA46639.2022.9811698. arXiv 2205.06311 | VERIFIED (Crossref, arXiv abstract) | Shield around a reinforcement-learning manipulator that stops the robot before a person can reach it. | Low-level stop for a fixed manipulator; not a commitment at the decision level. |
| Z. Sun, Y. Wang, D. Held, Z. Erickson. "Force-Constrained Visual Policy: Safe Robot-Assisted Dressing via Multi-Modal Sensing." arXiv 2311.04390 | PARTIALLY VERIFIED (arXiv page only; the RA-L 9(5) venue comes from the repository's November notes) | Learned dressing policy combined with a force constraint; 10 participants, 240 trials. | Constraint on force, not on a stale high-level decision; not mobile handover. |
| Z. Wang et al. (9 authors). "MobileH2R: Learning Generalizable Human to Mobile Robot Handover Exclusively from Scalable and Diverse Synthetic Data." arXiv 2501.04595 | PARTIALLY VERIFIED (arXiv abstract and HTML; no venue on the page, so treat as a preprint) | Mobile handover; demonstrations constrain the base to "a sector-shaped area directly facing the human", about 0.5 to 0.8 m away. | Human-to-robot direction; the frontal sector is a design assumption with no angle given. |

Meng et al. 2024 and He et al. 2022 (Part 1) are the closest robot-to-human mobile systems.

Not re-verified: A. Kupcsik, D. Hsu, W. S. Lee, "Learning Dynamic Robot-to-Human Object Handover from Human Feedback" (arXiv 1603.06390, comment "ISRR 2015"; arXiv page only), and the works named in the proposal's own gap paragraph (N2M2, Naik et al., RM-Planner).

Search queries used, verbatim:
1. `"Shields for Safe Reinforcement Learning" 2025`
2. `Meng "Fast and Comfortable Robot-to-Human Handover for Mobile Cooperation Robot System" 2024`
3. `"On-The-Go Robot-to-Human Handovers with a Mobile Manipulator" RO-MAN 2022`
4. `Sutton Precup Singh 1999 "Between MDPs and semi-MDPs" interrupting options "interruption" pdf incompleteideas`
5. `learning base placement mobile manipulator robot-to-human handover standoff pose human orientation reinforcement learning`
6. `runtime monitor OR shield learned high-level policy mobile manipulation human-robot interaction handover commitment withdraw`
7. `robot approach direction seated person handover user study field of view angle visibility threshold degrees planner`
8. `Torta Cuijpers Juola van der Pol "Modeling and testing proxemic behavior for humanoid robots" pdf approach direction 70 degrees seated`
9. `Sisbot "A Human Aware Mobile Robot Motion Planner" visibility criterion "field of view" hal pdf`
10. `Walters Dautenhahn Woods Koay "Robotic etiquette: results from user studies involving a fetch and carry task" HRI 2007`
11. `human-aware base placement robot-to-human handover mobile manipulator "base pose" OR "standoff" human posture orientation optimization user study 2022..2026`
12. `formal specification runtime verification human-robot handover signal temporal logic synthesized controller reactive`
13. `mobile robot handover seated person approach pose selection learning from user preferences "handover" "approach" "seated" mobile manipulator 2023 2024 2025 2026 study`
14. `Jauhri Peters Chalvatzaki "Robot Learning of Mobile Manipulation with Reachability Behavior Priors" arxiv`
15. `Mainprice Gharbi Siméon Alami "Sharing effort in planning human-robot handover tasks" abstract mobility human handover location`
16. `robot approach direction seated person user study front versus side handover OR delivery mobile robot 2020 2021 2022 2023 2024 2025 participants preferred`
17. `mobile manipulator robot-to-human handover replanning when human moves or turns after approach, base repositioning, "handover" "mobile" human-aware reactive base 2023 2024 2025 2026`
18. `reinforcement learning robot approach pose human "field of view" handover OR "object delivery" mobile robot learned standoff "seated" simulation policy`

## Part 3: the construct

**What the project's limit is.** `view_limit` is 1.2217 rad, a half-angle of ±70° of base bearing about the torso facing. `src/ranger_sim/config/handover.yaml` (lines 24 and 27) cites the repository's source [6] for it, which is Torta et al. 2012.

**Where 70° comes from.** Torta, Cuijpers, Juola and van der Pol (*Int. J. Humanoid Robotics* 9(4), article 1250028, 2012, DOI 10.1142/S0219843612500284; author version read in full):
- 9 participants (7 male, 2 female), seated on a chair.
- A small walking NAO approached from 4 m along five directions: 0°, ±35°, ±70°.
- The task was to stop the robot at a comfortable distance for communication. There was no handover.
- Direction was rated on a 5-point scale from Very Bad to Very Good.
- The paper reports "a substantial difference between the central directions of approach (±35°, 0°) and the more oblique directions (±70°)", and that the oblique ones "are in general perceived as uncomfortable".
- This is a descriptive statement about mean ratings. The reported ANOVA tests the fit of a second-order polynomial, not the 35/70 contrast. The left-right difference was not significant.
- 70° is the outermost condition tested, not an estimated threshold. Nothing between 35° and 70° or beyond 70° was tested.

**Findings from user studies with participants**

| Study | Setting | Finding on direction | Status |
|---|---|---|---|
| Dautenhahn et al., "How may I serve you?", HRI 2006, pp. 172-179, DOI 10.1145/1121241.1121272 | Seated; robot fetching an object; two live trials | "most subjects disliked a frontal approach"; left or right preferred; small preference for the right | Abstract only. N and approach angles not verified. |
| Walters, Dautenhahn, Woods, Koay, "Robotic etiquette", HRI 2007, pp. 317-324, DOI 10.1145/1228716.1228759 | Seated and standing; fetch and carry | Seated people "do not like to be approached by a robot directly from the front even when seated behind a table". Frontal is more acceptable when standing in an open area. From behind is disliked, "preferring the robot to be in view". | Abstract only |
| Koay et al., AAAI Spring Symposium 2007 (SS-07-07), pp. 18-24 | Seated; handover of a can; 12 participants | "a majority of the participants prefer the robot to approach from the front" | Abstract only; peer-review status not established |
| Koay et al., *Int. J. Social Robotics* 6(4):469-488, 2014, DOI 10.1007/s12369-014-0232-4 | Seated on a sofa; Care-O-bot 3; 19 first-time and 11 long-term participants; poses in front or "0.5 m to the right of the participants", at 0.5 m or 1 m | Object on the tray: the closer poses, "in particular from the side, are the most preferred". Object in the gripper: front preferred to a larger extent, and the authors advise approaching "in the user's field of vision". | Full text read. No bearing in degrees is given for the side pose. |
| Torta et al. 2012 | As above | ±70° rated uncomfortable, 0° and ±35° comfortable | Full text read |

Two more points from participant work:
- Strabala et al. (*J. Human-Robot Interaction* 2(1):112-132, 2013, DOI 10.5898/JHRI.2.1.Strabala; full text read) is not an approach-direction study. In its 24-participant study the robot approached seated participants from their right as a fixed design choice.
- Cakmak et al. (IROS 2011, pp. 1986-1993, DOI 10.1109/IROS.2011.6094735) concerns arm and object configuration, not base approach (per Strabala's description; full text not opened).

**Design assumptions in planners, without a user study of the angle**
- Sisbot et al. HRI 2008 uses visibility as a graded cost: "the effort required by the human head and body to get the object in his field" of view. There is no angular cutoff.
- MobileH2R restricts the base to a frontal sector on stated safety grounds, with no angle given.
- He et al. approach from the right by design.
- The review by Karwowski, Szynkiewicz and Niewiadomska-Szynkiewicz (*Sensors* 24(9):2794, 2024, DOI 10.3390/s24092794) summarises the preference as approach "from the front and within the human field of view". It repeats Torta's ±35°/±70° result and notes contradicting results.
- I found no planner or study that uses 70° as a visibility threshold.

**Newer work.** Fu et al. (arXiv 2610.14577, October 2026, preprint) report a 12-participant study in which in-view assistance helped. It gives no angle and does not concern handover.

**What a paper may honestly say.** The ±70° limit is a prespecified behavioural proxy. It is set at the most oblique approach direction that 9 seated participants rated uncomfortable for a small humanoid in a conversation task (Torta et al. 2012). It is not:
- a measured field of view;
- validated for handover, for a wheeled manipulator, or for this population;
- supported as a time integral: no source I opened supports "seconds outside the limit" as a measure of discomfort.

**Is a side approach disliked, preferred, or task-dependent?** Task-dependent and unsettled.
- For seated people, two abstracts report that a frontal approach is disliked and the sides preferred.
- One study prefers the front for handover.
- One full-text study prefers a close pose to the person's right for tray delivery, and the front for gripper handover.
- The consistent negative is approach from behind or out of view.

So a paper should report the metric as "time outside the ±70° proxy" and not as discomfort. It should also state that some seated-delivery studies favour a side pose that may lie outside the limit.

## What could not be verified

- Page numbers of Alshiekh et al. 2018.
- Whether the CACM article was externally refereed; the CACM publisher page (403).
- Full texts of Dautenhahn 2006 (N, approach angles), Walters 2007, Koay 2007, Cakmak 2011, Sisbot 2007 (T-RO) and Mainprice 2012.
- Walters et al. 2006, *Connection Science* 18(4):429-439: metadata only. The figures "59% right, 28% left, 13% front" and "90%" appeared only in search snippets and are not used above.
- The 58% and 75% figures for Koay 2007 and the Care-O-bot's height: these come from the repository's notes of 2026-11-25 and were not re-checked.
- Tsai et al. 2026 (SAGE, 403). A search snippet has it attributing a side-approach preference to Strabala et al. 2013; my reading of Strabala does not support that attribution.
- The venue of MobileH2R, the IROS presentation of Jauhri et al., and the RA-L venue of Sun et al.
- For Meng et al., the absence of a standoff criterion and of orientation handling is "not found in the text as read".
- The mean ratings at ±70° in Torta et al. are in a bar chart only; no numbers were extracted.

## URLs opened

**Read successfully**
- https://api.crossref.org/works/10.1145/3715958
- https://api.crossref.org/works/10.1109/RO-MAN53752.2022.9900642
- https://api.crossref.org/works/10.1016/S0004-3702(99)00052-1
- https://api.crossref.org/works/10.1613/jair.1129
- https://api.crossref.org/works/10.1609/aaai.v32i1.11797
- https://api.crossref.org/works/10.1142/S0219843612500284
- https://api.crossref.org/works/10.1145/1121241.1121272
- https://api.crossref.org/works/10.1007/s12369-014-0232-4
- https://api.crossref.org/works/10.1145/1228716.1228759
- https://api.crossref.org/works/10.1080/09540090600879513
- Crossref bibliographic queries (`api.crossref.org/works?query.bibliographic=...`) for Sisbot 2007, Cakmak 2011, Strabala 2013, Mainprice 2012, Kshirsagar 2019, Thumm 2022, Jauhri 2022 and Sisbot 2008
- https://arxiv.org/abs/2203.08423
- https://ar5iv.labs.arxiv.org/html/2203.08423
- https://arxiv.org/pdf/2203.08423
- https://arxiv.org/abs/1708.08611
- https://arxiv.org/abs/2501.04595
- https://arxiv.org/html/2501.04595v1
- https://arxiv.org/abs/2610.14577
- https://arxiv.org/abs/2203.04051
- https://arxiv.org/abs/1603.06390
- https://arxiv.org/abs/2205.06311
- https://arxiv.org/abs/2311.04390
- https://arxiv.org/abs/2203.13251 (opened in error, unrelated, not used)
- https://pmc.ncbi.nlm.nih.gov/articles/PMC11319614/
- https://pmc.ncbi.nlm.nih.gov/articles/PMC11086376/ (first 100,000 characters)
- https://www.jair.org/index.php/jair/article/view/10352
- https://www.jair.org/index.php/jair/article/download/10352/24759
- https://people.cs.umass.edu/~barto/courses/cs687/Sutton-Precup-Singh-AIJ99.pdf
- https://tugraz.elsevierpure.com/ws/portalfiles/portal/93576031/Shields_for_Safe_Reinforcement_Learning.pdf
- https://research.tue.nl/en/publications/modelling-and-testing-proxemic-behaviour-for-humanoid-robots/
- https://pure.tue.nl/ws/files/3666587/36595001684005.pdf
- https://researchprofiles.herts.ac.uk/en/publications/exploratory-study-of-a-robot-approaching-a-person-in-the-context-/
- https://researchprofiles.herts.ac.uk/en/publications/how-may-i-serve-you-a-robot-companion-approaching-a-seated-person/
- https://researchprofiles.herts.ac.uk/en/publications/social-roles-and-baseline-proxemic-preferences-for-a-domestic-ser/
- https://uhra.herts.ac.uk/handle/2299/7081
- https://uhra.herts.ac.uk/id/eprint/4332/1/906788.pdf
- https://sites.laas.fr/robots/jido/papers/hri245-sisbot.pdf
- https://homes.cs.washington.edu/~mcakmak/pdfs/2013/strabala2013jhri.pdf
- https://hrc2.io/assets/pdfs/papers/KshirsagaretalIROS19.pdf

**Blocked, failed or empty**
- https://cacm.acm.org/research/shields-for-safe-reinforcement-learning (403)
- https://ojs.aaai.org/index.php/AAAI/article/view/11797 (bot block)
- https://dblp.org/search/publ/api?q=On-The-Go%20Robot-to-Human%20Handovers%20Mobile%20Manipulator&format=json (bot block)
- https://hal-univ-tlse3.archives-ouvertes.fr/hal-01857545 (bot block)
- https://hal-univ-tlse3.archives-ouvertes.fr/hal-01976706v1 (bot block)
- https://projects.laas.fr/COGNIRON/review2-open/files/RA3-Appendices/UH-LAAS-1.pdf (domain refused)
- https://cdn.aaai.org/Symposia/Spring/2007/SS-07-07/SS07-07-004.pdf (domain refused)
- https://personalrobotics.cs.washington.edu/publications/cakmak2011human.pdf (domain refused)
- https://uhra.herts.ac.uk/bitstream/handle/2299/6788/903207.pdf (404)
- https://link.springer.com/article/10.1007/s12369-014-0232-4 (login redirect)
- https://scispace.com/pdf/a-human-aware-mobile-robot-motion-planner-1miap4wyrt.pdf (empty)
- https://www.tandfonline.com/doi/full/10.1080/09540090600879513 (403)
- https://journals.sagepub.com/doi/10.1177/10711813261500046 (403)
- https://researchgate.net/profile/Thierry_Simeon/publication/221473501_How_may_i_serve_you_A_robot_companion_approaching_a_seated_person_in_a_helping_context/links/0fcfd50f3dedb5b061000000.pdf (403)

Repository files read: `refine-logs/round-1-review.md`, `refine-logs/REVIEW_SUMMARY.md`, `refine-logs/FINAL_PROPOSAL.md`, `refine-logs/round-0-initial-proposal.md`, `src/ranger_sim/config/handover.yaml`, `src/ranger_sim/scripts/handover_config.py`, `src/ranger_sim/scripts/handover_recorder.py`, and `docs/research/academic-lit-human-friendly-robot-approach-and-handov-2026-11-25/research.md` with its `digests/verify-studies.md`.
