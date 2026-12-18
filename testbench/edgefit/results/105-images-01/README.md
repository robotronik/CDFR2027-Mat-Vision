# First edge-fit comparison — 18 December 2026

Linear-light edge-fit improved aggregate repeatability on this saved ELP dataset,
but reduced availability and introduced a significant regression on one far top
face. It is not ready to replace the live algorithm without further validation.
No production code or calibration was changed.

## Inputs and controls

- 105 original 1920 × 1200 PNGs: 21 scenes, five frames each, covering bare
  markers, flat blocks and three-block stacks at seven image locations.
- Dataset `da6bbc06f4ef4f7bbacc4c76098be12a`, stored at
  [five-position-benchmark-01](../../../datasets/five-position-benchmark-01).
  All 105 image hashes and the capture plan were verified.
- Original saved `intrinsics.json` and `config.json`, unchanged. This run uses the
  original calibration, not the later 100-view rational calibration. The complete
  active snapshots are also embedded in `manifest.json`.
- Reviewed image-space labels copied to `labels.json`. Thirty-five visible target
  faces give 175 potential observations; background faces are ignored. Two stack
  scenes have no labelled visible target and therefore no measurable target pose.
  They remain included in the 105 input images.
- Marker black squares: 80 mm; references: 100 mm. Blocks: 320 × 110 × 110 mm.
  Expected centres are 55/165/275 mm for the three flat layers. Bare-marker Z is 0.
- Baseline table pose shared between methods within each frame; original square
  pose solver unchanged. No height snapping, pose filtering, face fusion or
  height-dependent rejection. No whole-image resampling.
- Fixed algorithm parameters recorded in `manifest.json` and source hashes saved
  before the first replay. No fitting parameters were tuned after seeing results.
- Offline VM, GCC 13, OpenCV 4.11.0, one OpenCV thread. Not a live Panda FPS test.

A_current reproduces the earlier original-calibration replay: 169 valid poses,
36.1263 mm mean centre-height absolute error and 27.8519 mm mean 3D scatter.

## Fair comparison on identical observations

These values compare A against B/C on the **same 158 observations**, representing
33 faces (including seven bare-marker faces). Scatter is calculated per static
block-marker face as `sqrt(SD(x)^2 + SD(y)^2 + SD(z)^2)`, then averaged across
faces with repeated samples. Height MAE is also averaged across block faces.
Bare markers are scored separately. These are not measurements of physical block
centre XYZ ground truth; no independently surveyed X/Y positions were available.

| Metric | A: current refinement | B: encoded edge-fit | C: linear-light edge-fit |
|---|---:|---:|---:|
| Mean block-centre 3D scatter | 26.52 mm | 15.28 mm | **12.72 mm** |
| Mean block-centre height absolute error | 36.12 mm | 20.95 mm | **20.15 mm** |
| Mean centre X standard deviation | 17.52 mm | 9.89 mm | **8.64 mm** |
| Mean centre Y standard deviation | 8.92 mm | 6.24 mm | **4.24 mm** |
| Mean centre Z standard deviation | 14.84 mm | 8.23 mm | **6.85 mm** |
| Worst single centre-height error | 145.05 mm | 79.14 mm | **77.41 mm** |

C reduced mean 3D scatter by about **52%** and height MAE by about **44%** on the
paired observations. This does not establish submillimetre accuracy, nor a uniform
improvement at every position. Five frames per scene are a limited sample.

## Availability cost

| Method | Expected observations | Detected | Valid poses | Additional refinement rejections |
|---|---:|---:|---:|---:|
| A_current | 175 | 169 | 169 | 0 |
| B_edge_encoded | 175 | 169 | 158 | 11 |
| C_edge_linear | 175 | 169 | 158 | 11 |
| D_coarse_control | 175 | 169 | 169 | 0 |

Six missing detections are shared by all methods. Edge-fit rejects another 11 of
169 formerly usable observations (6.5%); valid-pose availability changes from
96.6% to 90.3% of the 175 labelled opportunities. Both edge-fit branches reject
the same observations. There is no fallback to baseline corners.

Exact additional rejections:

- `014-stack3-top_left_edge`, face_1: five frames, `edge_2:too_few_crossings`.
- `020-stack3-top_right_edge`, face_1: five frames, same reason.
- `018-block-top_right_edge`, face_1, frame-003: `edge_2:insufficient_line_support`.

The enlarged [top-left-stack example](examples/014-stack3-top_left_edge-face_1.png)
shows a strongly foreshortened top tag. On the first frame its third edge supplies
four crossings, below the six-crossing minimum. The profile/line support gate
rejects it; this does not mean the underlying ArUco decoder failed. The exact
optical cause of the insufficient support has not been isolated.

## Regressions and remaining problems

On `008-block-far_center`, top face_1, 3D scatter rises from **17.12 to 47.27 mm**.
The [five-frame comparison](examples/008-block-far_center-face_1.png) shows that
linear-fit poses switch between centre heights around 52–56 and 130–132 mm. In
three frames the estimated table-frame marker-normal Z is negative (about −0.55),
versus about +1 in the other two. Thus ambiguous pose selection remains a problem;
a small image reprojection residual does not ensure the correct face orientation.
These poses remain in the reported errors rather than being discarded.

Other regressions include the top-left flat block's side (4.67 → 8.42 mm scatter)
and top-left stack's upper side (7.28 → 13.12 mm). Some other faces improve greatly,
for example the middle stack's upper side (37.46 → 2.30 mm). Consult per-face
statistics rather than treating the overall mean as a guarantee.

The two visible faces of a block also still disagree substantially. On the same
28 available face pairs, mean inferred-centre separation changes from 106.07 mm
(A) to 56.29 mm (C), with C's worst pair still 191.56 mm. B's mean separation is
49.32 mm, so C does not win every metric. These are unmerged per-face hypotheses,
not a usable fused block estimate. See `same-block-agreement-summary.json`.

## Processing cost

Extra linear edge refinement averaged **1.70 ms per raw ID13 marker** in this VM
run (median 1.35 ms, p95 4.29 ms). This is a mean of per-frame per-marker costs,
not individually timed marker samples. It excludes detection, pose solving,
reference preparation, decoding and JSON output.

Mean A detection cost was 146.48 ms/frame; coarse detection plus C refinement was
151.19 ms/frame. These were separate passes with substantial VM timing variation;
A includes native refinement of all IDs, while C's extra refinement covers ID13
only. They cannot establish a precise deployment slowdown or expected live FPS.
A proper target-hardware benchmark remains necessary.

## Files and reproduction

- `results.jsonl`: complete native output, including failed observations, corners,
  crossings, normals, poses and timings. No pose outlier removed.
- `manifest.json`: exact calibration/configuration, methods and fixed parameters.
- `summary.json`: full availability and paired comparison statistics.
- `face-summary.csv`: each face's XYZ/yaw mean, standard deviation and extrema.
- `observations.csv`: individual poses and failure reasons; `failures.json`: failures.
- `same-block-agreement*.{csv,json}`: disagreement of independent face centres.
- `index.html`: readable per-face results; `examples/`: enlarged diagnostic crops.
- `provenance.json`, `first-run-source-hashes.json`: input/binary/source identities.

Build/run instructions and algorithm explanation: [edge-fit README](../../README.md).
The raw PNG dataset is reused, not duplicated in this folder. Production code,
calibration and live server configuration remain unchanged. No commit/push was
performed for this experiment.
