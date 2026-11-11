# Progress

Update at the end of every session: what was done, where we stopped, what's next.

## Where we stopped (2026-11-11)
- Pipeline built and verified on turntable scans converted to robot format:
  - `data/cube` (turntable_04, box): neighbour gap 2.00 → 0.565 mm, 97 % within 3σ.
  - turntable_05 (lattice cube): 3.37 → 1.69 mm, 60 % (repetitive lattice confuses ICP); visually good. Only run in
    a scratchpad, not saved here.
- The user judged the pipeline ready for real robot testing. Camera settings are final.
- Handover from the demo-repo session: CLAUDE.md + docs/ written; project-wide `../CLAUDE.md` added.

## Next steps (to agree with the user; nothing started)
Before the robot arrives:
- [ ] Copy raw turntable captures from `../ME470-point-cloud-demo/data/` (~160 MB) into `raw/` (git-ignored) and
      back them up. Must happen before the demo repo is deleted.
- [ ] Make this folder a git repo (then GitHub).
- [ ] Operator-GUI integration: what `run()` must offer the GUI (progress callbacks, errors, partial scans, return
      values), and validation of the scan folder / JSON inputs.
- [ ] Optional: incidence-angle (grazing) filter as a config option (off by default).
- [ ] Optional: 360° turntable scan (12 × 30°) to test the pose graph on a loop vs chained ICP.
- [ ] Optional: ICP degeneracy check (information-matrix eigenvalue ratio).
- [ ] Optional: convert turntable_05 into `data/` and rerun with H ≈ 70 mm.

When the robot is assembled: follow `docs/robot_testing.md` (inputs, sanity checks, tuning in pipeline order);
log each test in `docs/test_log.md`.

## Open questions
- Accuracy requirement for pass / rescan (no spec yet).
- Final working distance (~0.5 m, not final) → σ and pixel pitch.
