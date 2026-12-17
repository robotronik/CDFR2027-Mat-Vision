# Reproduce the calibration study offline

Run from the repository root. No camera, robot or network connection is needed.
The checked-in raw data and numeric snapshots are sufficient. Python helpers use
only the standard library. Native tools need C++17, CMake and OpenCV with ArUco.
Use the mast's actual OpenCV build for final deployment comparisons. The archived
local comparisons used 4.11.0, while Panda capture/native pilots used 4.15.0-dev.

## Build and check

```bash
cmake -S testbench/calibration -B testbench/calibration/build \
  -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR=/path/to/your/opencv/build
cmake --build testbench/calibration/build -j2
ctest --test-dir testbench/calibration/build --output-on-failure
python3 testbench/calibration/verify_recordings.py \
  testbench/calibration/datasets/elp-free-01 \
  testbench/calibration/datasets/motion-sequence-03
```

OpenCV_DIR on the current VM is /home/gabriel/opencv-build/build, and on the
current Panda /home/visiontronik/build. Substitute a real path on your machine.
MAST_SOURCE defaults to this repository; override it with -DMAST_SOURCE=/path/to/mast
if needed. These targets build offline programs, not a server or camera service.

## Fit default model variants

```bash
python3 testbench/calibration/collect.py fit \
  testbench/calibration/datasets/elp-free-01 \
  --binary testbench/calibration/build/calibration-study \
  --output testbench/calibration/reports/default-fit-01
```

The original collector's deterministic 80/20 split is preserved here. Native
calibration-study keeps its historical default initialization / 100-iteration
settings. Default fisheye initialization can fail its conditioning check; the
failure must remain visible. Archived reports additionally contain the seeded
experiments, whose flags/source are retained under results/*/source-snapshots/.
Some archived scripts contain original absolute paths as provenance; prefer the
portable commands below for rerunning the later protocols.

## Guarded consecutive-block validation

```bash
python3 testbench/calibration/cross_validate.py \
  testbench/calibration/datasets/elp-free-01 \
  --build testbench/calibration/build \
  --output testbench/calibration/reports/blocked-validation-01
```

Defaults reproduce five consecutive groups of 20 usable captures, with two
neighbours on either side removed from training. Seeds use the independent
historical intrinsics from before collection, never a full-current-dataset fit.
Standard D starts at zero; rational D starts at the historical coefficients;
fisheye D starts at the recorded tan-series seed. Maximum 500 iterations,
epsilon 1e-10, intrinsic guess enabled, LU for standard/rational and conditioning
checks for fisheye. Each fold fits 76–78 views. All 54 corners of fit images are
used; each held-out board pose uses 36 corners and scores the other 18 in original
image pixels. No input view is changed or dropped as an outlier.

The output retains per-fold fit input, parameters, view failures, baseline scores,
protocol/seed/binary hashes and aggregate summary.json. Aggregate RMS is weighted
by scored corner count; failed folds/views remain explicit. A low score on the
remaining successful views cannot hide failures. Consecutive grouping reduces
adjacent-capture leakage but does not prove independent poses or sessions.

## Replay the existing 105 block PNGs

```bash
python3 testbench/calibration/replay_blocks.py \
  testbench/datasets/five-position-benchmark-01 \
  --models testbench/calibration/results/blocks-105-calibration-replay-2026-12-15/models.json \
  --labels testbench/calibration/results/blocks-105-calibration-replay-2026-12-15/labels.json \
  --build testbench/calibration/build \
  --output testbench/calibration/reports/block-replay-01
```

The seven models are embedded numeric K/D arrays; old machine paths in their
source fields are historical annotations, not paths the replay opens. Label
files belong to the indicated dataset ID and were reviewed in image coordinates.
The wrapper verifies the existing 105 PNG hashes, runs mathematical checks,
detects raw corners once, replays all models and produces poses.csv,
face-summary.csv, summary.json and comparison.csv. Outputs must be in a new
folder. Original PNGs and labels are not edited. There is no model-dependent ROI
selection, filtering, height snapping or multi-face fusion. Fisheye uses its
own undistortion/projection path. Read the recorded optical-state mismatch and
small-sample limitations before interpreting a model as physically better.

The replay uses archived seven-model definitions, not an automatic selection of
a new calibration fit. To test new candidates, prepare a separate models JSON
with explicit name, fisheye boolean, 3×3 K and flat D values; retain provenance
and confirm matching camera/image/optical conditions. Never pass fisheye D to a
standard production distortion loader.

## Saved undistortion previews and motion data

The first-study report has standalone preview/index.html and preview-02/index.html
with original, existing, standard, rational and fisheye PNGs from two saved photos.
These are the initial-study candidates; they were not replaced by expanded fits.
View them in a browser or open their PNGs directly. Visual straightness alone
is not proof of correct depth.

Motion sequence 3 is included with 150 PNGs at ~5 samples/s; see its README and
frames.jsonl. Actual motion must be reviewed from images. No temporal filter
comparison has yet been performed, and these snapshots do not establish full-rate
camera latency. The focus-motion.md guide explains how to collect another take
later; that live step is separate from all offline commands above.
