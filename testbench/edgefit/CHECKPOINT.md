# Edge-fit checkpoint — 18 December 2026

Completed the first offline physical-image evaluation. No live integration,
deployment, commit or push. User operates hardware/SSH and pushes Git themselves.

Read [README.md](README.md) for reproduction and
[results/105-images-01/README.md](results/105-images-01/README.md) for findings.
All code, per-frame outputs, hashes, labels and diagnostic examples are saved here;
no /tmp files are required to read the report or rebuild the experiment.

- 105 verified original PNGs; fixed original calibration/solver; baseline table
  pose shared within each frame. All reference localizations succeeded.
- Baseline matches prior replay. On identical 158 observations, 3D scatter changes
  26.52 -> 12.72 mm and height MAE 36.12 -> 20.15 mm with linear-light edge-fit.
- Additional rejection cost: 11 of 169 formerly usable observations, including
  two complete five-frame top faces. No fallback or pose outlier removal.
- Some accepted poses regress: far-centre top-face scatter 17.12 -> 47.27 mm,
  including inconsistent normals. Face-centre agreement remains too poor for
  confident block fusion. No claim that edge-fit universally solves accuracy.
- Nine synthetic checks and two reporting checks pass. Local OpenCV 4.11.0;
  LattePanda 4.15.0-dev behavior/timing has not been validated.
- Native parameters frozen before first dataset replay. Reporting improvements
  made afterward did not change raw poses or native algorithm parameters.

Suggested next discussion: inspect edge-support failures and ambiguous pose
selection, then decide whether to test adjustments on separate data or move to
explicit flat/upright constraints. Those algorithms remain unimplemented here. Temporal filtering and live integration
are later work.
Preserve unrelated dirty block/UDP prototype files when preparing any commit.
