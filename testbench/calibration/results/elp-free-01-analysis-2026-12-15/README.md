# ELP checkerboard calibration comparison — 2026-12-15

87 raw photos; 67 have full checkerboard detections. All 87 PNGs decoded and
matched recorded SHA-256 values. No active calibration, camera setting, server,
production source or raw photo was changed. Raw images remain in
`/home/gabriel/Robotronik/mast-import/elp-free-01` (215 MiB); this results folder
does not duplicate them. Recorded geometry: 6×9 internal corners, 25.8 mm squares,
1920×1200 image mode. Source recording ID is in analysis-provenance.json.

## Results

Intrinsics use 54 training views. Exactly the same 13 held-out views and 234
scored corners are used for every reported validation score. Each held-out pose
uses 36 corners; the other 18 corners are scored in original distorted pixels.
Smaller values are better. This measures checkerboard reprojection, **not mm of
block error**. Existing calibration is scored without refitting its intrinsics.

| Model | Training RMS, px | Validation RMS, px | Validation p95, px | Maximum, px |
| --- | ---: | ---: | ---: | ---: |
| Existing active calibration | — | 0.2644 | 0.4810 | 1.1414 |
| New standard 5-coefficient | 0.2062 | 0.2500 | 0.4884 | 0.7574 |
| New rational 8-coefficient | 0.1918 | 0.2288 | 0.4451 | 0.7749 |
| New fisheye 4-coefficient, seeded initialization | 0.1921 | 0.2373 | 0.4540 | 0.7677 |

All successful fits scored all 13 validation views with zero validation failures.
The rational fit reduces validation RMS by about 13.5% against the existing
intrinsics, a modest improvement. This is not evidence that rational distortion
is universally preferable, nor proof that block depth errors are solved.
The old saved rms field uses a different metric on different images; it must not
be compared directly with these scores.

Training only on the 40 views with minimum corner spacing >=8 px, retaining the
same 13 validation views, gives RMS 0.2504 for standard and 0.2293 for rational.
The original all-view fits give 0.2500 / 0.2288 respectively. Removing those 14
small training views therefore has negligible effect here. It does not show that
4–6 px checkerboard cells are accurately located or sufficient on their own.

## Fits, initialization and numerical solver

- Saved corners were detected on LattePanda OpenCV 4.15.0-dev. Offline fitting,
  baseline scoring and diagnostics used local C++ OpenCV 4.11.0. No corner
  re-detection was substituted. Final candidates should be checked on the actual
  mast/OpenCV build before deployment.
- Standard/rational fits used CALIB_USE_LU for their linear solve, otherwise the
  original model/termination settings. Original SVD runs were interrupted after
  their standard fits; rational was not silently marked successful. Standard
  SVD/LU RMS agrees at 0.2061615541252 px (validation 0.250033439420 px).
  The LU variant passed the existing three-model synthetic self-test.
- Fisheye's default initialization failed CALIB_CHECK_COND on both training
  sets. These failures are preserved in all-views/fisheye4.json and
  fit-spacing-at-least-8px/fisheye4.json; **no offending view was removed**.
- A separate seeded fisheye fit succeeded on all 54 fit views, retaining
  CALIB_CHECK_COND and adding CALIB_USE_INTRINSIC_GUESS. Initial K used rounded
  existing values fx=607, fy=604, cx=987, cy=505; initial D was
  [1/3, 2/15, 17/315, 62/2835], a tan-series seed, then all these parameters were
  optimized. Its exact source and output are archived separately. No validation
  points were used to initialize or fit intrinsics.
- Source snapshots include the exact temporary evaluators. Their absolute local
  paths document this run; adapt paths for another machine. They are experimental
  analysis sources, not production camera code. Main calibration tools remain
  unchanged by these runs. fit-input.json records exact fitting inputs; its
  relative raw-image paths refer to the original source recording.

## Coverage and limitations

Corner pixel bounds: x=92.6..1866.6, y=44.9..914.5. Counts in a 3×4 image grid
(top row first) are:

```
205 717 995  91
275 163 530 439
 20  48  57  78
```

Coverage is much weaker at the bottom of the image, particularly below y=915;
accuracy there is not validated. Contact sheet shows every third accepted view.
Estimated board normal tilt from the old calibration averages ~34 degrees,
with maximum ~79 degrees; inferred optical-axis depth averages ~1.34 m and
reaches ~2.07 m. These are fitted estimates, not measured distances/angles.
Some very tilted or small boards still need visual scrutiny.

The capture split is every fifth usable view, not a fully independent session;
nearby photos can be correlated and make validation optimistic. Corners are
measured image features, not exact ground truth. The recording reports
focus_auto=1 and focus_absolute=425: software checked reported settings stayed
consistent, but this is not proof of locked optics or absence of internal focus
changes. Do not equate control values with a measured focus history.

Inverse projection round-trip on the 3,618 observed corners has max <0.000035 px
for all four models with iterative standard undistortion. This checks internal
consistency, not calibration accuracy. A sampled radial-only sanity check on
standard/rational models for normalized radius 0..2.5 found positive radial
slopes and no denominator zero. Observed normalized radii reach ~1.72. This is
not a full-field injectivity proof or validation outside sampled image regions.

## Recommended next test

Keep active calibration unchanged until comparing the new rational candidate
in an isolated mast test config. Use a stationary loose marker at table level
(expected z~0) and one flat block with visible top and side tags (expected marker
heights 110 and 55 mm), at near/mid/far positions. Record means, scatter and
failures with the old and new intrinsics on the **same raw images**. Table pose
must be recalculated consistently for each intrinsic model. Do not normalize Z
or smooth errors away during this comparison.

Rational/standard coefficients use the mast's existing projection family;
fisheye coefficients require a model-aware undistortion/PnP/projection path and
must never be loaded as ordinary standard distortion. Candidate JSON parameters
remain nested intentionally so the current intrinsics loader cannot mistake
these experiment outputs for a deployable calibration file.
