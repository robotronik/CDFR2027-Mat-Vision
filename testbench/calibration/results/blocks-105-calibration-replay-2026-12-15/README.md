# Seven-calibration replay of the 105-image block benchmark — 2026-12-15

## Practical finding

Recalibration changes the average heights slightly but does not materially reduce
within-scene jitter in this replay. The existing saved calibration already uses
standard rational distortion; rational54/rational80 are refits in that family,
not the introduction of a new projection model to an uncalibrated camera.

| Calibration | Bare marker Z MAE, mm | Block-centre Z MAE, mm | Mean centre Z SD, mm | Mean centre 3D RMS scatter, mm |
| --- | ---: | ---: | ---: | ---: |
| Existing saved calibration | 57.34 | 36.13 | 15.32 | 27.85 |
| Standard, 54 fit views | 65.44 | 39.34 | 15.78 | 28.60 |
| Rational, 54 fit views | 57.34 | 35.84 | 15.36 | 27.98 |
| Fisheye, 54 fit views | 58.32 | 36.84 | 15.33 | 27.93 |
| Standard, 80 fit views | 62.06 | 37.47 | 15.54 | 28.21 |
| Rational, 80 fit views | 53.53 | 34.58 | 15.31 | 27.85 |
| Fisheye, 80 fit views | 55.17 | 36.61 | 15.32 | 27.86 |

MAE is mean absolute error against geometrical height, averaged equally over
eligible physical marker faces (first average observations within a face, then
average faces). SD is population standard deviation of repeated frames within
one stationary scene. 3D scatter is sqrt(SD_x² + SD_y² + SD_z²) within a face,
then averaged across faces. This measures repeatability, not absolute XYZ error.
There are only five images per scene (some markers were detected in fewer), so
these are descriptive results, not a significance claim for future matches.
No outlier was removed, no filter/height snapping applied, and faces were not
fused into one block estimate.

Rational80 improves the block-centre height MAE by about 1.55 mm (4.3%), while
mean 3D scatter changes by only -0.007 mm. That is not a useful stability fix.
Mean centre X SD changes 18.58 -> 18.61 mm, Y SD 9.87 -> 9.84 mm. Individual
locations can improve or worsen; inspect face-summary.csv, not only averages.

## Examples which the new calibration does not fix

- Single block at far centre, side face: expected centre Z=55 mm. Existing
  mean is -70.34 mm, rational80 mean -70.34 mm. Z SD is 12.32 / 12.34 mm.
- Single block top-left, top face: expected centre Z=55 mm. Existing mean is
  -20.48 mm, rational80 mean -22.02 mm. Centre 3D scatter is 77.84 / 77.72 mm.
- Far-centre stack, top face: expected top-block centre Z=275 mm. Existing
  centre Z ranges 253.09..353.60 mm; rational80 256.00..356.49 mm. Z SD remains
  43.46 / 43.43 mm.

These demonstrate that these calibration refits do not address the dominant
instability of the current corner/pose pipeline. They do not prove the existing
intrinsics perfect, or prove that resolution, target geometry, physical movement
or calibration are irrelevant.

## Dataset integrity and association

Dataset ID: da6bbc06f4ef4f7bbacc4c76098be12a.
Source: testbench/datasets/five-position-benchmark-01.
21 complete scenes × 5 raw PNGs = 105 images; all recorded raw hashes verified.
Images are 1920×1200 from the ELP Global Shutter camera. No image, existing
label file or dataset metadata was changed. Raw images are not duplicated here.

Cached raw detection yielded 62 image-coordinate face anchors, including
background blocks outside the tested scene. The assistant reviewed original
scene contact sheets and context crops, classified 35 target faces and ignored
27 background anchors. The assignments are explicit in labels.json and can be
reviewed against scene-contact.jpg / reviewed-face-context.jpg. Physical type
and stacking level were assigned visually, never inferred from calculated Z.
Assumptions: flat blocks, directly stacked layers of 110 mm, centred markers on
the four long faces. Bare marker height=0; top-face heights=110/220/330 mm;
side-face heights=55/165/275 mm; corresponding block centres=55/165/275 mm.

No target marker was visible/detected in the inspected bottom-left stack scene
015 or bottom-right stack scene 021. They are retained in raw results and marked
unscorable for target pose; they are not called calibration failures. The user
had already identified the bottom-left stack as outside the field of view.
Bottom-right classification is the assistant's visual assessment and is recorded
for review. Hidden or cut-off faces are not assumed detector misses.

Of 175 potential samples for the 35 visible target-face anchors, 169 were detected:
- top-left loose marker: 2/5;
- top-right loose marker: 3/5;
- top-right single-block top face: 4/5;
- all other 32 anchors: 5/5.

The identical 169 valid observations are used for every model. No face association
failures occurred. Every calibration localized all 105 table frames. These are
conditional raw detector counts; calibration cannot improve them in this replay
because corners are deliberately detected once and reused unchanged.

## Controlled computation

- Current saved ArUco dictionary and detector settings, including ArUco3 off and
  the same subpixel settings, were used to detect raw-image corners once.
- No model-dependent ROI filtering was used. Intended targets were selected by
  reviewed image-coordinate anchors within an 8 px gate, not XYZ, avoiding
  calibration-dependent inclusion and accidental background/block mixing.
- Same current marker pose solver: IPPE_SQUARE, with existing iterative fallback.
- Table pose recalculated for each frame and calibration from the same raw
  reference-marker detections and known table geometry. The production 50 px
  table-residual rejection threshold was retained in original image pixels.
- Centre = marker position minus 55 mm along its outward face normal. Bare
  markers have no artificial block centre assigned.
- Fisheye parameters were handled with fisheye::undistortPoints into virtual
  same-K pixels and zero standard distortion before the same PnP methods.
  Table and marker reprojection residuals were recomputed using the fisheye
  forward model in original distorted pixels. Fisheye coefficients were never
  passed as standard k1,k2,p1,p2 coefficients. Its table refinement objective is
  in virtual pixels; this experimental adapter is not deployed production code.
- 42 synthetic end-to-end table+marker recoveries across seven calibration
  models passed; maximum centre error 0.00582084 mm. This validates the adapter's
  ideal mathematical path, not physical accuracy.
- Local replay uses C++ OpenCV 4.11.0. The mast and original saved-corner
  checkerboard collection used 4.15.0-dev; local marker detections can differ.
  Thus this is a controlled comparison within this local OpenCV run, not a claim
  that its absolute numbers reproduce the live mast. Reproduce on the mast's
  OpenCV version before any deployment decision. Offline timing is not live FPS.

## Important optical-state limitation

Block-dataset session metadata reports focus_auto=1, focus_absolute=384.
The new checkerboard study reports focus_auto=1, focus_absolute=425.
This does not prove that the physical ELP lens changed, but the mismatch means
we cannot assert identical optical conditions. A calibration made under changed
focus can be inappropriate for older photos. Same model name, camera identity
and resolution alone are not sufficient to guarantee compatibility.
A clean deployment test should verify/hold optical state and collect independent
checkerboard and block frames under the same conditions.

X/Y and yaw were not measured against ground truth in this benchmark. Therefore
this report measures changes and repeatability in those axes, not absolute
accuracy. For rational80, mean absolute paired changes in block-centre X/Y/Z
are 6.13 / 3.12 / 4.00 mm against the existing calibration; a changed coordinate
is not necessarily an improved coordinate. The expected heights also depend on
the stated setup and visual face/layer labels; review those if a scene differed.

## Which parameters were tested?

models.json embeds all exact K/D values and source hashes. Existing is the
calibration saved with this dataset. 54-view candidates are from the first
checkerboard collection (13 held out). 80-view candidates are from the expanded
collection (20 held out). Standard80/rational80 use the continued fit-only seeded
solutions with lower training objective than default initialization; no block
benchmark points or expected Z values were used in those fits. Fisheye candidates
use the separately recorded successful seeded fit. No all-100-view deployed fit
or new production calibration was created.

## Files and next action

- index.html: readable per-face means/SD for all models.
- poses.csv: all paired frame-level marker XYZ, yaw, centre XYZ and residuals.
- face-summary.csv / JSON: per-face means, SD, min/max and height errors.
- comparison.csv / summary.json: aggregate comparison above.
- results.jsonl / corners.jsonl: full raw replay and fixed corner input.
- labels.json, contacts, model parameters and provenance/source snapshots.

Do not change the live calibration merely because checkerboard RMS decreased.
A sensible next experiment is the proposed edge-fit corner extraction on the
same benchmark, with calibration held fixed, because calibration refitting alone
has not reduced these frame-to-frame variations. Confirm optical state for a
new physical validation session. Neither filtering nor normalizing Z should be
used to conceal the errors while evaluating that change.
