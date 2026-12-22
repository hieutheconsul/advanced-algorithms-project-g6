# Session Context Log — Advanced Algorithms Project (Topic Selection)

> This log keeps the context so work can continue in this folder.
> Date: 2026-11-08 · Tool: Claude Code (Claude Opus 5.5), used for research and drafting. **Declare this in the report's AI-use appendix (§5.4).**

## Files in this folder

| File                                        | What it is                                                                                                                                                       |
| ------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `Advanced_Algorithms_Project_Topics_EN.pdf` | The course brief: 12 topics, the evaluation framework, the rubric, deliverables                                                                                  |
| `Topic_Selection_Report.md`                 | Main output: ranking, common guidance, and one guide per topic (resources → approach → structure → tasks & outputs), plus a checklist                            |
| `Session_Context_Log.md`                    | This file: prompts, decisions and answers so far                                                                                                                 |
| `Topic_Handbook.md`                         | One section per topic for all 12 topics: Ranking · Required outputs · Approach · Resources · Terminology (web-verified Nov 2026), plus corrections to the report |

## Team facts (decided)

- **3 members**: A = team leader, B, C = integrator / reproducibility.
- Language: **Python 3.10+**.
- Ranking basis (chosen by the user): a multi-criteria score combining implementation effort, theory/proof difficulty, resource availability, compute burden, and grade potential vs. risk.

---

## Prompt 1 (user)

> Context:
> I'm going to choose the topic as team assignment
> Please refer to this PDF, we only choose the topics within
> My team has 3 members
>
> I want a summary:
> * Hard ranking of each topic:
>   - Will need to based on
> * How we can find the resource to do the assignment
> * What approach should we follow
> * How the assignment should structured
> * What tasks should define, and what is recommended output for that tasks
>
> You can use Internet to find the resource to fill the gap you need to generate report.
> Then save your finding into md file in Assignment folder

**Clarifying questions asked → answers**
- Ranking basis? → **All four:** multi-criteria score, implementation effort, theory/proof difficulty, grade potential vs. risk.
- Language? → **Python.**

**Output:** created `Topic_Selection_Report.md` (first version).

- Recommendations in that version: Topic 6 first, then 11, then 4, with 9 as the ambitious pick.
- Topics to avoid: 12, 3, 8, 10.

**Gaps found during research:**
- No maintained Python ECBS (Topic 9).
- No pure-Python boustrophedon decomposition that handles holes (Topic 5).
- The OMPL and Drake pip packages cover Linux/macOS only.
- Reference code may be used for cross-checking only; the core algorithm must be the team's own work.

---

## Prompt 2 (user)

> If I choose the medium level, the team assessment won't be high.
> Any else suggestion?

**Answer (summary):**
- The rubric (§6.2) has **no weight for topic difficulty**. It grades analysis 20%, experiments 25%, video 25%, implementation, reproducibility and overview 10% each, plus a bonus of up to +1. Harder topics give more room for deep analysis but raise the risk of missing the minimum requirements.
- Suggested options, in order of expected score:
  1. **Topic 11: Multi-robot CCPP (Med–Hard).** Best balance: NP-hardness from Partition, a constant-factor approximation, a MIP bound, Python reference code (DARP, LS-MCPP), and a perfect 3-way split.
  2. **Topic 7: 3D inspection (Hard).** The most doable "Hard" topic: greedy set cover H(n), TSP approximations; `trimesh` + `pulp` + `elkai`. The risk is the 3D visibility code.
  3. **Topic 9: CBS/ECBS (Med–Hard).** Strongest proofs. The risk is Python runtime, so use `numba` and multiprocessing.
  4. **Topic 6 + turn-minimizing spanning-tree extension.** Lowest risk; the extension goes beyond Medium and earns the bonus.
- Still avoid 12, 3, 8 and 10 in 6–8 weeks with Python.

---

## Prompt 3 (user)

> Please restructure the md file in the way:
> Each topic will have the same structure:
> * How we can find the resource to do the assignment
> * What approach should we follow
> * How the assignment should structured
> * What tasks should define, and what is recommended output for that tasks

**Output:** rewrote `Topic_Selection_Report.md`.

- **Part 1:** TL;DR (recommending 11 > 7 > 9 > 6 with an extension), ranking of all 12 topics, grade potential.
- **Part 2:** common guidance: resource strategy, Python stack, approach, report/repo/video structure, generic task template.
- **Part 3:** Topics 1–12, each with the same sections N.1 Resources · N.2 Approach · N.3 Structure · N.4 Tasks & outputs (owners A/B/C, week-by-week).
- **Part 4:** submission checklist.

---

## Prompt 4 (user)

> Can we sync the context to this folder: …/Thầy Lê Hồng Trang/Assignments
> All the prompts and the output as well, I will continue work on that folder

**Output:** copied `Topic_Selection_Report.md` and this log into the Google Drive (Obsidian) folder.

---

## Prompt 5 (user, new session)

> Please load the @Session_Context_Log.md into context, so we can continue work here

**Output:** context loaded; no files changed.

---

## Prompt 6 (user)

> So please use the Internet access, you can use subagent to explore the knowledge.
> Then generate new md for me, and save in this local folder
> It will cover all the topics, each topic will have:
> - Ranking
> - Requirement output
> - Approach to solve
> - Resource we need to epxlore
> - Terminologies

**Output:** created `Topic_Handbook.md`.
- **Research:** 3 parallel web-research agents, covering Topics 1–4, 5–8 and 9–12. Links were checked through arXiv, Crossref, the GitHub API and PyPI.
- **Structure:** an overview ranking table and setup facts, then sections N.1–N.5 for each topic, then Appendix A (corrections to the report) and Appendix B (next steps).
- **Key new findings:**
  - Use **Python 3.12**: recent shapely, networkx, pulp and cvxpy dropped 3.10.
  - Drake 1.58 needs Python ≥ 3.12 and macOS 26+ arm64 or Ubuntu 24.04+.
  - OMPL 2.0.1 has no Windows wheel.
  - Python MAPF code now exists (`pymapf`, `EECBS-py`), so the Topic 9 gap is smaller.
  - There is still no public ε\* code (T8) and no pure-Python polygon BCD with holes (T5).
  - ST-RRT\* was published at ICRA 2022.
- The ranking scores are unchanged.

---

## Ranking snapshot (1 = hardest)

| Rank | # | Topic | Score |
|---|---|---|---|
| 1 | 12 | Multi-robot motion planning (continuous) | 4.20 |
| 2 | 3 | GCS / geometry-guided | 3.85 |
| 2 | 8 | Online CCPP | 3.85 |
| 4 | 10 | Large-scale MAPF | 3.75 |
| 5 | 7 | 3D inspection | 3.45 |
| 6 | 5 | Boustrophedon + GTSP | 3.10 |
| 7 | 9 | CBS / ECBS | 2.95 |
| 7 | 1 | Informed sampling | 2.95 |
| 9 | 11 | Multi-robot CCPP | 2.65 |
| 10 | 2 | Narrow-passage sampling | 2.35 |
| 11 | 4 | Metaheuristics vs. A\* | 1.80 |
| 12 | 6 | Grid CCPP | 1.65 |

Weights: theory 20%, implementation 25%, resource scarcity 20%, compute 15%, grade risk 20%.

## Open next steps

- [ ] Team decides on the topic (shortlist: **11**, 7, 9, or 6 + extension).
- [ ] Assign members A/B/C as in that topic's section N.4.
- [ ] Week 1: write `docs/plan.md` (main paper, baseline, metrics, benchmarks, tuning/reporting split), create the shared Git repo, and have every member commit from their own account.
- [ ] Double-check venues and years of classic references before citing (the PDF also warns about this).
- [ ] Verify the scoring weights, bounds and the compute estimate in the report against your own judgement and the papers.
