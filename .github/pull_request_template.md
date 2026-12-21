## Summary
<!-- What does this PR change and why? One or two sentences. Link the task card ID (e.g. W2-A5) and the issue (Closes #N). -->

Task card: 
Closes #

## Requirement IDs touched
<!-- From docs/requirements_matrix.md, e.g. M2, T1, E1, §3.2-(a)-3. Write "none" if this is pure infrastructure. -->

- 

## Checklist
- [ ] Tests added or updated for every changed module, and `pytest -q` passes locally
- [ ] Randomness goes through a `numpy.random.Generator` passed in by the caller (no `random`, no global `np.random`); no reporting seeds (>= 1000) used before the E1 freeze
- [ ] No hand-typed numbers in the report: tables / `numbers.tex` come from `analysis/tables.py`, figures from `analysis/plots.py`
- [ ] Core algorithm code is our own; author code is only used under `src/gcsplan/crosscheck/`; borrowed code is credited
- [ ] AI use for this PR logged in `docs/ai_use.md` (tool, purpose, files, what was verified by hand)
- [ ] Committed from my own GitHub account
- [ ] Merge with a merge commit or rebase, **not squash** (squash hides authorship; Plan §7.3)
- [ ] At least one reviewer from another member requested

## Notes for the reviewer
<!-- What to look at first, known limitations, open questions. -->
