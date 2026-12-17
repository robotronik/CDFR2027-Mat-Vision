# Calibration study: saved views, distances and model validation

This experiment collects raw checkerboard images and fits several lens models
without replacing the active mast calibration. The server continues to own the
camera. Python uses its localhost snapshot API; C++ performs chessboard detection
and offline calibration. No second video capture, filter or production solver is
installed by these tools. User operates all SSH/camera commands.

## Checked-in data and results from 15 December 2026

Start with [findings and proposal status](docs/findings.md), then
[offline reproduction commands](docs/reproduce.md). This folder is research and
capture tooling; it does not install an experimental algorithm into the mast.

- [120 checkerboard photos / 100 usable views](datasets/elp-free-01/README.md).
- [Motion sequence 3: 150 full-resolution PNGs](datasets/motion-sequence-03/README.md),
  with timing and focus readings; included at the operator's request.
- [First calibration comparison](results/elp-free-01-analysis-2026-12-15/README.md),
  including saved-photo undistortion previews.
- [Expanded calibration and five blocked checks](results/elp-free-01-expanded-2026-12-15/README.md).
- [105-image block calibration replay](results/blocks-105-calibration-replay-2026-12-15/README.md),
  per-frame XYZ/yaw and per-face mean/SD/min/max CSVs and visual face labels.
- [Read-only focus and timed-motion capture](focus-motion.md).

The raw images newly included here total about 662 MiB before Git compression:
~293 MiB checkerboards plus ~369 MiB motion. Individual PNGs are below 3 MiB and
use ordinary Git, without LFS. Config and calibration snapshots are recording
inputs, not replacements for the ignored live data/ files. Sequence 1 and the
unsuccessful sequence 2 stay local. No current capture or temporary build is
included. Raw source bytes and archived experimental reports are preserved.

The expanded rational fit improved blocked checkerboard score, but the block
replay's mean 3D scatter remained ~27.85 mm. Its ~1.55 mm mean height-error gain
does not justify claiming that calibration solved the depth instability.
Reported optics differed between old block and new checkerboard recordings;
read the limitations before interpreting model differences or deploying a fit.

## Free capture: n, two seconds, one photo

For the current manual workflow, keep the already-running clean-image mast server
open. The new `--free` flag is a Python-only change: no native rebuild or server
restart is needed after copying the updated `collect.py` to the LattePanda.

```bash
python3 ~/mast-calibration-study/testbench/calibration/collect.py capture \
  --free --countdown 2 --min-spacing 0 \
  --binary ~/mast-calibration-study/build/calibration-study \
  --output ~/mast-calibration/elp-free-01
```

Type **n + Enter** to save one photo after two seconds, then the prompt returns.
Type **q** when finished; **status** shows counts. There are no position labels or
fixed photo count. Repeat the command with the same folder to resume. Choose
varied distances, tilts and image coverage yourself. Keep the camera/lens fixed.

Every captured PNG is retained, including board-not-found, too-small and duplicate
attempts. The script separately reports usable calibration views, so raw photo
count can exceed usable count. Corner inspection happens after the photo is saved
and may take extra time before the next prompt. There is no automatic fitting or
replacement of the active calibration during collection.

Every fifth usable view is reserved for validation, with the others used for fit.
This automatic split is less controlled than a preplanned geometric split; nearby
photos can be correlated and make validation optimistic. Change the board pose
between shots, and review independent physical pose checks afterward. The fitter
needs at least 8 fit and 3 validation views (normally at least 15 usable views in
free mode); 50–100 varied readable views is the intended practical collection.

When done, use the same `fit` subcommand with the free-capture folder:

```bash
python3 ~/mast-calibration-study/testbench/calibration/collect.py fit \
  ~/mast-calibration/elp-free-01 \
  --binary ~/mast-calibration-study/build/calibration-study \
  --output ~/mast-calibration/elp-free-01-models-01
```

No `--allow-partial` is required for free capture; it has no preset plan to finish.
The optional guided 50/100-view protocol remains documented below.

## Recover previously saved far views rejected by the old cutoff

Exit the capture prompt with `q`, leaving the mast server running. After updating
only `collect.py` (no native rebuild needed), run on the LattePanda:

```bash
python3 ~/mast-calibration-study/testbench/calibration/collect.py reassess \
  ~/mast-calibration/elp-free-01 --min-spacing 0
```

The recovery command locks the recording, checks saved hashes and backs up the
original study metadata. It adds previously spacing-rejected detections whose
full corners were already found, keeping existing usable views and fit/validation
assignments. It never changes PNGs or native inspection sidecars. Photos without
detected corners remain excluded; near-duplicates also remain excluded. The
recorded capture spacing policy becomes zero, so resume with `--min-spacing 0`.
A small-spacing warning is recorded, not an assertion of reliable corners.

Accepted candidates are not automatically given statistical uncertainty weights.
To test whether small views help, fit once normally, then in a different output
folder with `--fit-min-spacing 8`. That option excludes smaller **fit** views only;
the validation views remain identical, making the comparison interpretable:

```bash
python3 ~/mast-calibration-study/testbench/calibration/collect.py fit \
  ~/mast-calibration/elp-free-01 \
  --binary ~/mast-calibration-study/build/calibration-study \
  --fit-min-spacing 8 --output ~/mast-calibration/elp-free-01-models-large-fit-only
```

There must still be at least 8 eligible fit and 3 validation views. The original
study stays unchanged. `fit-input.json` and provenance list the exact retained
views/excluded training IDs; original raw-image paths refer to the source recording.
Pixel validation error still does not establish metric pose accuracy, especially
when validation corner measurements themselves have little resolution.

## Why change the old workflow?

The current production calibrator defaults to 20 accepted views, rejects a detected
board occupying less than 4% of the image, and fits `CALIB_RATIONAL_MODEL` directly.
It only compares movement with the previous accepted view, does not assess full
pose/coverage diversity, and does not save raw accepted checkerboard images for
re-fitting other models. Its reported `rms` is the mean Euclidean point error on
fit images, not the global RMS returned by OpenCV. These are capture/validation
limitations, not proof that the current rational model is wrong.

Source audit: `include/matvision/config.hpp:112–119`, `src/calibration.cpp:347–405`,
`src/calibration.cpp:102–120` and `src/calibration.cpp:435–460`. The existing CLI
already accepts `--frames N`; 20 is a default, not a hard-coded maximum. Increasing
that number alone does not fix board-size rejection, missing coverage or validation.

With the saved ELP focal length (~607 px), a front-facing board with 6×9 internal
corners and 25.8 mm squares has roughly a 78×125 px internal-corner bounding box at
1 m: about 0.4% of 1920×1200. This is a pinhole estimate, not a measured distance.
The old 4% test consequently pushes that board much closer to the camera.

50 or 100 images are practical collection budgets, not a universal minimum or guarantee.
Diverse readable observations matter more than many near-duplicate views. Keep
some closer views as well as working-range views, cover image edges, vary tilt,
and use a flat, rigid, measured target. Keep the final image mode, focus and lens
settings fixed. A larger target may be needed at the far end of the working range.

## Collection protocol

The default board is 7×10 squares = **6×9 internal corners**, square width **25.8 mm**.
The full 100-view plan combines:

- Four intended distance bands: near, mid-near, mid-far, working-far.
- Five image zones: centre and four corners.
- Five orientations: front, tilt left/right, tilt up/down.

These are operator instructions, not measured metres, angles or camera poses.
Choose the bands across the useful working range; do not make all observations
front-facing or distant. Moderate tilts must leave all corners readable.
One orientation in every distance/zone group is assigned to validation: 80 fit
views and 20 validation views. Alternatively, `--views 50` selects 40 fit and 10
validation views spread across **all four distance bands and all five zones**.
It is not the first half of the 100-view sequence. The split is fixed before
fitting any model. Start with 50 if preferred; rerunning the same output directory
with `--views 100` extends the plan, preserving accepted images and their split.
The original study metadata is backed up; do not reduce the count when resuming.

Each `next` captures one raw PNG after a configurable countdown. The detector is
`findChessboardCornersSB` with normalization/exhaustive/accuracy flags. There is
no minimum board-area gate. All internal corners must be found and a small
image-edge margin is required. The former 8 px minimum rejected detected far
views and is no longer the default: `--min-spacing 0` disables the hard spacing
cutoff. Detected corners below 8 px are retained as experimental candidates with
an advisory warning. Eight pixels is neither an OpenCV requirement nor an accuracy
guarantee. Detectability is not proof of good subpixel measurements; small-cell
views can be noisy/biased and need comparison with independent checks. Blur
sharpness is reported for review. A larger target remains useful when available.

Very similar corner sets across earlier accepted views are rejected with a
1.5 px symmetric nearest-point gate; this is a duplicate heuristic, not a rigorous
observability test. Rejected/interrupted PNG attempts and their reasons are kept.
Resume skips accepted views and checks image hashes, settings and reported optics.
Never force the far poses simply to complete a count. If a larger print is used,
measure its new square size and start a new study with `--square-size MM`.

## Build

From the mast repository root on the computer where OpenCV is installed:

```bash
cmake -S testbench/calibration -B testbench/calibration/build \
  -DOpenCV_DIR=/path/to/opencv/build -DCMAKE_BUILD_TYPE=Release
cmake --build testbench/calibration/build -j2
ctest --test-dir testbench/calibration/build --output-on-failure
```

For the transfer bundle on the present LattePanda:

```bash
cmake -S ~/mast-calibration-study/testbench/calibration \
  -B ~/mast-calibration-study/build \
  -DMAST_SOURCE=/home/visiontronik/CDFR2027-Mat-Vision-block-test \
  -DOpenCV_DIR=/home/visiontronik/build -DCMAKE_BUILD_TYPE=Release
cmake --build ~/mast-calibration-study/build -j2
ctest --test-dir ~/mast-calibration-study/build --output-on-failure
```

Synthetic tests check known pinhole/rational/fisheye fits, focal recovery,
withheld-corner pixel scoring and SB detection/spacing rejection. Python tests
exercise plan splitting, duplicate/hash checks and detection-mode restoration
without a camera. They are not a physical calibration validation.

## Prepare a separate capture configuration

Run on the LattePanda, using the existing working ELP configuration:

```bash
python3 ~/mast-calibration-study/testbench/calibration/collect.py prepare \
  --project ~/CDFR2027-Mat-Vision-block-test \
  --base-config config/global-shutter-height-test-02.json
```

This creates `config/calibration-study.json`, preserving camera settings and the
existing calibration path, with drawing and block publishing disabled. It does
not start/stop the server or change lens settings. It refuses to overwrite a
conflicting config. Existing calibration bytes are unchanged.

Stop the old server with Ctrl+C in its terminal before launching one instance:

```bash
cd ~/CDFR2027-Mat-Vision-block-test
./build/matvision-server --config config/calibration-study.json
```

Use the new collector below, **not the web Calibrate button**. The production
AutoCalibrator is unchanged and that button still invokes its original behaviour.
The GUI image can help place the board, but these clean snapshots have no overlays.

In another SSH terminal:

```bash
python3 ~/mast-calibration-study/testbench/calibration/collect.py capture \
  --binary ~/mast-calibration-study/build/calibration-study \
  --output ~/mast-calibration/elp-study-01 --views 50 --countdown 5
```

`next` saves an attempt, `status` prints counts, `quit` stops. Hold the board still
once the countdown ends. Use a longer countdown if working alone. The collector
pauses detection for the snapshot and restores the previous mode; camera capture
continues. It does not change exposure/focus. Unsupported optical controls remain
unknown; reported autofocus is observed, not locked or assumed functional. Check
physical focus before recording and keep it fixed through the working range.

## Fit three models on the same recorded corners

After collecting, on the LattePanda (or transfer the entire folder and work offline):

```bash
python3 ~/mast-calibration-study/testbench/calibration/collect.py fit \
  ~/mast-calibration/elp-study-01 \
  --binary ~/mast-calibration-study/build/calibration-study \
  --output ~/mast-calibration/elp-study-01-models-01
```

Output directories must be new. For an explicitly preliminary comparison before
finishing the selected 50/100-view plan, use `--allow-partial` after at least 8 fit and 3 validation
views. Missing planned views are recorded; such a subset does not validate areas
or distances not represented. Review rejected/blurred observations and coverage.

| Model | Distortion coefficients | Meaning |
|---|---|---|
| `pinhole5` | k1, k2, p1, p2, k3 | Standard OpenCV perspective model with radial/tangential distortion |
| `rational8` | The above plus k4, k5, k6 | Current model family; more radial flexibility, potentially less well constrained |
| `fisheye4` | k1, k2, k3, k4 in the fisheye angular model | A different projection/distortion formula, not just fewer coefficients |

Only fit views determine intrinsics. For each held-out view, board pose is fitted
from 2/3 of its corners; pixel errors are scored on the other 1/3, using the model's
proper projection in the original distorted image. Fisheye pose uses fisheye
undistortion to normalized coordinates before standard PnP. Fit RMS, held-out
mean/RMS/p95/max, per-view errors and failures are retained. The held-out labels
are whole views; the corner split also avoids scoring the same points used to
estimate that validation view's pose. No automatic outlier removal or model winner
selection occurs. Failed views stay explicit; averages over successful views
must not hide failures.

More coefficients or large coefficient values alone do not prove overfitting.
Compare fit versus held-out performance, image coverage and physical plausibility;
inspect the radial mapping and fit stability before production use. The study also
records actual corner-coverage counts in a 3×4 image grid, not just intended zone
labels.

Held-out reprojection checks generalization, **not independent metric pose truth**.
A warped board, print error, optical-state changes or inadequate image coverage
can still cause biased block positions. Compare known-height/known-position
observations afterward. Use earlier block images only if their optical state and
image mode match the new calibration; otherwise record new checks.

The output parameter arrays are nested under `parameters`, rather than the mast
loader's `camera_matrix`/`dist_coeffs` schema. No candidate can silently replace
current intrinsics. The standard mast currently treats every file as the standard
OpenCV model: **fisheye coefficients cannot simply be copied into it**. Supporting
fisheye in production requires model-aware undistortion, PnP, table localization,
projection and ROI handling. Even standard/rational candidates should be reviewed
before any explicit export/refit/deployment decision. Models here use the fit
subset; there is no automatic final refit on all captured views.

## Smoothing comes after calibration

The suggested filter may have been a one-pole exponential/RC-style filter or the
**1€ (One Euro) filter**; the name is not confirmed. These reduce jitter by adding
a temporal trade-off; they do not repair a wrong lens model or constant height
bias. A one-second time constant would produce substantial lag for moving blocks.
A synthetic camera simulation validates assumptions/code only; it cannot measure
the actual physical lens, target or mounting errors. No smoothing or simulation-
derived replacement calibration is enabled in this study.

## References

- [OpenCV standard camera calibration](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)
- [OpenCV fisheye model](https://docs.opencv.org/4.x/db/d58/group__calib3d__fisheye.html)
- [OpenCV interactive calibration and coverage](https://docs.opencv.org/4.x/d7/d21/tutorial_interactive_calibration.html)
- [Calib.io target, distance and pose-diversity guidance](https://calib.io/blogs/knowledge-base/calibration-best-practices)
- [1€ filter authors' page](https://gery.casiez.net/1euro/)
