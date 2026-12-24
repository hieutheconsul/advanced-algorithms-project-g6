# 12. References, Team Contributions, and AI Use

## 12.1 References

The numbers below retain the citation assignments used throughout Sections 2–10; [6] resolves the Canny–Reif citation in Section 8. Section 10 is the FPP reproduction despite its legacy filename, `10_references.md`.

[1] T. Lozano-Pérez and M. A. Wesley, “An algorithm for planning collision-free paths among polyhedral obstacles,” *Communications of the ACM*, vol. 22, no. 10, pp. 560–570, 1979. [Publisher record](https://doi.org/10.1145/359156.359164).

[2] T. Marcucci, P. Nobel, R. Tedrake, and S. Boyd, “Fast Path Planning Through Large Collections of Safe Boxes,” *arXiv:2305.01072v2*, 2024. [Paper record](https://arxiv.org/abs/2305.01072). This is the version identified as the reproduction target in Sections 2 and 10.

[3] S. Karaman and E. Frazzoli, “Sampling-based algorithms for optimal motion planning,” *The International Journal of Robotics Research*, vol. 30, no. 7, pp. 846–894, 2011. [Publisher record](https://doi.org/10.1177/0278364911406761).

[4] T. Marcucci, J. Umenberger, P. A. Parrilo, and R. Tedrake, “Shortest Paths in Graphs of Convex Sets,” *SIAM Journal on Optimization*, vol. 34, no. 1, pp. 507–532, 2024. [Publisher record](https://doi.org/10.1137/22M1523790).

[5] T. Marcucci, M. Petersen, D. von Wrangel, and R. Tedrake, “Motion planning around obstacles with convex optimization,” *Science Robotics*, vol. 8, no. 84, art. eadf7843, 2023. [Article record](https://doi.org/10.1126/scirobotics.adf7843).

[6] J. Canny and J. Reif, “New lower bound techniques for robot motion planning problems,” in *Proceedings of the 28th Annual IEEE Symposium on Foundations of Computer Science*, pp. 49–60, 1987. [Publication record](https://doi.org/10.1109/SFCS.1987.42).

## 12.2 Team Contributions

The responsibilities below follow the active project `README.md`, `report/README.md`, and Git activity. A commit author or section draft does not prove the full amount of individual work. **[Owner review pending: confirm the actual technical responsibilities and final section ownership.]**

| Member | Repository-supported responsibilities | Confirmation needed |
| --- | --- | --- |
| Hiếu | Visibility Graph + A* baseline; shared map/collision contract; original-map figures and benchmark/report activity. | Confirm final technical scope, section ownership, video and submission roles. |
| Thư | Partial FPP implementation, FPP QA and 25/100/400-box paper reproduction; FPP report activity. | Confirm final technical scope, section ownership and video role. |
| Toàn | GCS and PRM* implementations; common benchmark runner/results and GCS/PRM* path QA; related report activity. | Confirm final technical scope, section ownership and video role. |

**Contribution percentages:** Hiếu **[owner-confirmed % pending]**; Thư **[owner-confirmed % pending]**; Toàn **[owner-confirmed % pending]**. No percentage can be derived reliably from commit counts, section ownership, or the current repository record.

**Section ownership and video:** **[Each member to confirm Sections 1–12 reviewed/owned, presentation or editing roles, and final submission responsibility.]** The repository does not verify a finished video or individual video contributions.

## 12.3 AI-Use Disclosure

The active `docs/ai_use.md` records two uses of **Claude Code (Claude Opus 5.5)** by “member A”: project-plan preparation with web research (20 November 2026), and task-card drafting plus Wave 1 repository scaffolding with Claude Code subagents (21 December 2026). The first row says A reviewed the plan, while approval by B and C was still pending; the second row says owner review was pending. The archived `archive/docs/WORKLOG.md` and `archive/docs/HANDOVER.md` additionally describe Claude Code and subagents used in Toàn's earlier project branch, with verification and commits attributed there to `huatoanduong`. These archived accounts should be reconciled with the active log and confirmed by the owner before the final declaration. “Member A” is not treated here as a confirmed identity for every active-log entry.

**ChatGPT/Codex** assisted with repository review, bibliography and contribution wording, WP1 benchmark postprocessing, WP4 radius-sensitivity and WP5 scaling/profile scripts and documentation, and this report refresh/assembly. A separate WP3 instrumentation draft exists in the workspace but is **excluded from the adopted report evidence**. These statements describe the visible assistance in this workspace, not an individual team member's declaration or proof of human verification. **[Owner review pending: inspect the AI-assisted code, calculations, prose, citations, and any additional uses before submission.]**

**Individual declarations pending:** Hiếu **[confirm tools, purposes, affected files, and personal verification]**; Thư **[confirm tools, purposes, affected files, and personal verification]**; Toàn **[confirm tools, purposes, affected files, and personal verification, including the archived Claude Code account]**. The repository does not establish that every AI-assisted text or code change was reviewed by its named owner, so the team must confirm that statement before including it as a final declaration.

## 12.4 Reproducibility Pointers

The maps, configuration, raw benchmark data, FPP reproduction data, and rerun instructions are identified in Section 11.4 and `docs/REPRODUCE.md`.
