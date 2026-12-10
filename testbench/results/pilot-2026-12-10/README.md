# Pilot comparison — 10 December 2026

Earlier ELP global-shutter experiment: **two stationary single-block scenes,
20 images each**, one at the table centre and one farther away. This is the
40-image pilot, not the current 21-scene / 105-image recording. No new physical
measurements were made when these files were organized.

Dataset ID: `8b4db97a6b494664b4d36c5264f37467`.
Native results below used **OpenCV 4.15.0-dev**, 1920 × 1200 PNGs, the saved
height-test-02 calibration, 80 mm block markers and 100 mm references. Blocks
were flat, 320 × 110 × 110 mm. Top-marker truth was 110 mm; side-marker truth
55 mm. XY/yaw were not measured. Optical controls were observed, not changed;
reported autofocus was 1, so this was not a focus-locked experiment. The LattePanda
clock was incorrect; original metadata dates are retained rather than corrected.

## Solver changes made little difference on these images

Mean marker height ± population SD, in mm:

| Face | Expected Z | A: current IPPE | B: IPPE + LM | C: iterative |
|---|---:|---:|---:|---:|
| Centre top | 110 | 78.6 ± 11.1 | 78.3 ± 10.2 | 78.3 ± 10.2 |
| Centre side | 55 | 48.8 ± 7.8 | 48.4 ± 7.3 | 48.4 ± 7.3 |
| Far side | 55 | 10.6 ± 14.2 | 11.2 ± 13.7 | 11.2 ± 13.7 |
| Far top | 110 | 97.7 ± 5.8 | 97.5 ± 5.8 | 97.5 ± 5.8 |

Each non-far-top face had 20 valid samples; the far top had 14/20. Refinement did
not remove the biases. Mean per-marker solve costs were about 0.038 ms for A,
0.240 ms for B including its initial A solve, and 0.306 ms for C. These are offline
single-thread solve times, not a live FPS result. Both IPPE candidate poses are
retained in the raw results for ambiguity diagnosis.

## Corner methods helped some faces but regressed on another

Same saved images, current pose solver and frozen baseline table pose/ROI.
Mean marker height ± population SD, in mm:

| Face | Expected Z | A: current | B: subpixel radius 2 | C: subpixel radius 3 | D: AprilTag-style |
|---|---:|---:|---:|---:|---:|
| Centre top | 110 | 78.6 ± 11.1 | 92.5 ± 7.4 | 38.6 ± 7.7 | 109.9 ± 0.8 |
| Centre side | 55 | 48.8 ± 7.8 | 39.6 ± 16.5 | 47.5 ± 14.6 | 60.9 ± 1.3 |
| Far side | 55 | 10.6 ± 14.2 | 34.0 ± 12.2 | 89.9 ± 16.0 | 43.4 ± 2.3 |
| Far top | 110 | 97.7 ± 5.8 | 84.6 ± 7.6 | 87.0 ± 14.4 | 68.9 ± 24.9 |

The first three faces were detected in all 20 images for all methods. Far top
was detected 14/20 by A/B/C and 12/20 by D; D also had three inconsistent top-face
normals among those 12. On the 11 far-top images shared by A and D, height MAE was
12.0 mm for A versus 36.5 mm for D. Thus D's regression was not explained only by
comparing different subsets of detected frames.

D reduced central two-face block-centre disagreement from 36.6 mm mean to 9.4 mm,
but did not provide a universal improvement. The offline detector/refinement pass
was about 64–65 ms for A/B/C and 331–339 ms for D, excluding shared reference work.
This was a single-thread comparison and is **not the live mast FPS**. No detector
or solver was globally replaced as a result of this pilot.

The native 4.15 runs had no frame/reference failures; their baseline control
matched 74 current-solver marker observations. Local 4.11 workflow validation
produced different detections and one shared reference-frame failure. Those local
results are not substituted for the native numbers in this folder.

## Files and provenance

- `solvers/`: raw per-frame JSONL, original summary/manifest and a compact CSV.
- `corners/`: corresponding files plus the earlier baseline control.
- `labels.json`: manually reviewed image-space anchors for the pilot's faces.
- `provenance.json`: dataset identity and SHA-256 of the archived source outputs.

These earlier outputs were archived without rerunning the hardware experiment.
The [40 original PNGs and replay inputs](../../datasets/pilot-2026-12-10/README.md)
are included under `testbench/datasets/pilot-2026-12-10`, with unchanged original
image bytes/capture metadata and reviewed face labels. Images are stored once,
not duplicated inside this results folder. The original source recording under
ignored `data/pose-solvers-2026-12-10` is also preserved locally.

The new 105-image recording is a separate dataset under
`testbench/datasets/five-position-benchmark-01`; its integrity/completeness checks
passed, but it has not yet been labelled/replayed for method comparisons. These
pilot tables are not results for that new recording.

No outliers were removed or heights normalized. Statistical precision is limited
by this pilot's two locations and twenty images per scene. Method definitions and
comparison controls are in [methods](../../docs/methods.md).
