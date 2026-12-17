# Expanded ELP calibration study — 2026-12-15

## Import audit

120 PNG attempts, 100 usable views. The 33 added photos were all accepted.
All 120 raw images have distinct SHA-256 values, decode at 1920×1200 and match
recorded hashes. The 87 earlier images and all 67 earlier usable-view records
match the archived initial study exactly. No duplicate image files or changed
old image content was found. Re-importing the same filenames does not add
another observation to the fitting manifest. Reported camera settings signature
and capture protocol are unchanged. This is not a measurement of lens stability.

Source: `/home/gabriel/Robotronik/mast-import/elp-free-01`.
Same study ID as the first collection. Exact source metadata and hash are saved
in original-study.json / audit.json. Raw images are not duplicated here.
No active calibration, production source, camera setting or server was changed.

## Was the 80/20 split randomized?

**No.** Collection assigned every fifth accepted view to validation: 80 fit and
20 validation after extension, previously 54 fit and 13 validation. Existing
split assignments were retained. This is an interleaved deterministic split,
not random sampling or guaranteed independent poses. Close captures can be
correlated. Randomizing individual photos would not ensure independence either.
The symmetric board-corner RMS (including a 180-degree ordering reversal) from
each validation view to its nearest training view had minimum 20.70 px and
median 61.50 px; none was below 20 px. This diagnostic finds no near-identical
corner layouts at that threshold, but it does not prove statistical independence.

## Stronger check: blocked cross-validation

The 100 usable captures were sorted by filename/capture order. Five consecutive
blocks of 20 were used. Each fold held out one full block, removed the two usable
captures immediately before and after that block from training, and fitted on
the remaining 76 or 78 captures. Every usable view was validated exactly once.
Protocol and all per-fold image IDs are in blocked-crossvalidation/protocol.json.

Each validation pose is solved with 36 of the board's 54 corners; the other 18
are scored in original distorted-image pixels. No validation view was used to
fit the intrinsic parameters. Five folds contribute 1,800 scored corners per
model. Values below aggregate squared errors with their sample counts; they
are not averages of per-fold RMS or p95 values.

| Model | Blocked validation RMS (px) | Maximum corner error (px) | Failed validation views |
| --- | ---: | ---: | ---: |
| Existing active calibration, not refitted | 0.2419 | 1.1414 | 0/100 |
| Standard 5-coefficient | 0.2577 | 1.4959 | 0/100 |
| Rational 8-coefficient | 0.2168 | 0.7702 | 0/100 |
| Fisheye 4-coefficient | 0.2219 | 0.7815 | 0/100 |

All 15 model/fold fits succeeded. Rational is best on this particular blocked
protocol and better than standard in all five folds, but its small difference
from fisheye should not be treated as proof of one universally correct lens
model. Standard calibration is not automatically improved by fitting it afresh.

These are still same-session checks. Similar poses could recur in non-adjacent
blocks. No true pose labels exist for this free collection, so these are capture
blocks, not asserted pose-disjoint groups. Success does not establish millimetre
block accuracy: the board pose itself is estimated, and systematic model errors
can partly be absorbed in that pose. An independent session / physical depth
check remains necessary. Repeatedly choosing methods on these data can also
make the reported validation optimistic.

## Initial interleaved comparison and fit initialization

The original 13 validation views were retained, plus seven new validation views.
Previous fits did not see either set as intrinsic training images. The table
keeps the original 13 separate from the added seven and from all 20.

| Calibration | Original 13 RMS | Added 7 RMS | All 20 RMS |
| --- | ---: | ---: | ---: |
| Existing active calibration | 0.2644 | 0.2589 | 0.2625 |
| Previous 54-view standard | 0.2500 | 0.3039 | 0.2701 |
| Expanded standard, default initialization | 0.2380 | 0.2901 | 0.2574 |
| Expanded standard, continued fit-only initialization | 0.2482 | 0.2966 | 0.2661 |
| Previous 54-view rational | 0.2288 | 0.2188 | 0.2254 |
| Expanded rational, default initialization | 0.2333 | 0.2557 | 0.2414 |
| Expanded rational, continued fit-only initialization | 0.2310 | 0.2273 | 0.2297 |
| Previous 54-view fisheye | 0.2373 | 0.2368 | 0.2371 |
| Expanded fisheye, seeded initialization | 0.2347 | 0.2444 | 0.2382 |

Adding photos did not clearly improve the rational model on the fixed original
validation set. The previous rational fit remains slightly better on all 20
interleaved validation images. These are small pixel differences, not evidence
for a new production calibration. The collection is more diverse and provides
a better basis for testing, but more images are not inherently more accuracy.

Standard/rational default initialization with 100 iterations gave training RMS
0.2535 / 0.2443 px. Starting instead from previous *training-only* fits gave
0.2078 / 0.1875 px. Continuing those fits with a 500-iteration budget changed
neither their printed training nor validation scores. All initial results are
retained; no views/outliers were removed to improve scores. Better training fit
did not always give better validation fit. Default fisheye initialization failed
its conditioning check; seeded fisheye succeeded without deleting any view.

The blocked protocol used the same initialization recipe across folds: historical
calibration K; standard distortion initially zero; rational distortion initially
historical; fisheye distortion initially the tan-series seed
[1/3, 2/15, 17/315, 62/2835]. It used CALIB_USE_INTRINSIC_GUESS, LU for standard
models, and up to 500 iterations / epsilon 1e-10. No fit based on the current
100 images was reused to initialize another fold. Thus full-data fitted camera
parameters did not leak into held-out folds. Seeds were based only on the
pre-existing calibration and mathematical series.

The existing native synthetic self-test passed for that initialization variant
(three models, focal recovery, held-out scoring and checkerboard detection).
Saved corner detection used Panda OpenCV 4.15.0-dev; fitting/scoring used local
OpenCV 4.11.0. No corner re-detection replaced the recorded points. Source
snapshots and hashes are included; temporary absolute paths document this run.

## Coverage and next test

Corner coverage by a 3×4 image grid, top row first:

```
 205 717 1111  91
 472 480 1089 645
 106 242  156  86
```

Bottom coverage improved from 203 to 590 corner observations, but the lowest
observed y is only ~991 out of 1200. The very bottom remains untested. The contact
sheet includes every other new photo. Board planarity, corner bias and reported
auto-focus behaviour remain possible limits, not established causes.

Do not collect endless similar photos merely to lower fitted RMS. Next compare
physical marker/block heights and scatter on identical independent raw images
using the existing and candidate calibrations, recomputing the table pose for
each. Do not normalize Z or filter errors away in that comparison. Fisheye also
requires its own projection/undistortion path in production; its coefficients
are not interchangeable with standard distortion coefficients. No deployment
was made. Candidate output parameters remain nested and experimental.
