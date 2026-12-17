# Findings from the 15 December calibration session

This research package does not deploy a new calibration or production algorithm.

## What was measured

The first collection contained 67 usable checkerboard views (54 fit / 13 held
out), extended to 100 usable views (80 / 20). All 120 attempted photos are kept.
Standard 5-coefficient, rational 8-coefficient and fisheye 4-coefficient models
were compared. Every fifth accepted view was held out; this was not randomized.
Five blocked folds subsequently held out 20 consecutive captures and excluded
2 neighbours on each side, fitting on 76–78 views. Repeated poses elsewhere and
same-session correlation remain possible. Validation is not independent metric
pose truth; a board pose is still estimated for each validation view.

| Model | Blocked validation RMS, pixels | Maximum error, pixels |
| --- | ---: | ---: |
| Existing saved calibration | 0.2419 | 1.1414 |
| Standard | 0.2577 | 1.4959 |
| Rational | 0.2168 | 0.7702 |
| Fisheye | 0.2219 | 0.7815 |

These combine 1,800 withheld corner errors per model, with zero failed validation
views. Default fisheye initialization failed in earlier fits; a recorded seeded
initialization succeeded without dropping the offending images. Initialization
and training/validation differences are retained in the detailed reports.
The existing saved calibration already belongs to the rational family.

## Independent saved-block replay

We reused all 105 raw images from the existing 21-scene benchmark. ArUco corners
were detected once and reused unchanged across seven calibration candidates.
Table pose was recalculated per frame/model; the current square pose solver was
held fixed. Reviewed image anchors identified 35 target faces and excluded
background blocks. 169 valid observations were common to every model. Two edge
stack scenes were unscorable for target pose because markers were outside view.

| Calibration | Mean block-centre height MAE, mm | Mean centre Z SD, mm | Mean centre 3D scatter, mm |
| --- | ---: | ---: | ---: |
| Existing rational | 36.13 | 15.32 | 27.85 |
| New standard, 80 fit views | 37.47 | 15.54 | 28.21 |
| New rational, 80 fit views | 34.58 | 15.31 | 27.85 |
| New fisheye, 80 fit views | 36.61 | 15.32 | 27.86 |

Recalibration improved average height error by ~1.55 mm for rational, with
essentially no jitter improvement. Only five images per scene were recorded;
these are descriptive results, not formal significance or rare-failure estimates.
No outlier removal, filtering or height snapping was used. X/Y/yaw have no measured
absolute ground truth. Per-face centre estimates were not fused into a block.

Important limitations: block recording focus reports 384, new checkerboards 425,
with autofocus enabled. A true optical change is not established, but identical
optics cannot be assumed. Replay used local OpenCV 4.11.0 while the mast used
4.15.0-dev; raw detector outputs can differ between versions. Fisheye needs its
own projection path and is not interchangeable with standard distortion arrays.
The saved candidate parameters are intentionally not production calibration files.

## Why a small pixel error can coexist with poor XYZ

Checkerboard reprojection RMS is an average fit to detected checkerboard corners,
not a universal ArUco corner uncertainty or a millimetre pose guarantee. Four small
marker corners can be biased or noisy despite a good lens fit. For illustration,
an 80 mm marker at 1.5 m, with focal length ~600 px, is ~32 px wide: a 1 px width
error corresponds to roughly 48 mm camera-depth error in simple front-facing
pinhole geometry. Conversion to table coordinates distributes depth errors into
X/Z. Planar pose ambiguity and estimated table pose can amplify variation.
This does not establish the cause of every recorded outlier.

## Status of the colleague's proposals

| Proposal | Current state |
| --- | --- |
| More varied calibration and lens models | Tested and archived; modest block-height gain, no material jitter gain |
| Overfitting checks | Interleaved holdout plus guarded consecutive-block cross-validation; independent physical tests still needed |
| Linear-light edge-fit corner extraction | Not implemented/reproduced here; colleague's ~32 to ~4.2 mm result is not our measurement |
| Constrained X/Y/yaw with flat/upright/layer hypotheses | Not applied; current comparisons use free 6-DOF marker poses |
| Marker-to-centre conversion | 55 mm inward offset used per face; multi-face fusion not evaluated here |
| GameElement position/layer/vertical representation | Discussed; integration does not itself improve pose estimation; actual block is ~320×110×110 mm |
| Low-pass/exponential filtering | Not applied; sequence 3 now supplied for later tests; smoothing adds lag and does not remove constant bias |
| Higher resolution / vibration / optical stability | Remain physical factors; these replays do not isolate every contribution |

Next isolate corner extraction while keeping calibration fixed, then assess
physical pose constraints separately. Freeze table pose only as a clearly labelled
offline diagnostic unless actual mast motion has been accounted for. Verify optical
state before a new calibration/deployment session. No production settings were
changed during these investigations.

## Detailed reports

- [First 67-view study](../results/elp-free-01-analysis-2026-12-15/README.md)
- [Expanded study and blocked validation](../results/elp-free-01-expanded-2026-12-15/README.md)
- [105-image block replay, full CSVs and limitations](../results/blocks-105-calibration-replay-2026-12-15/README.md)
- [Motion sequence 3](../datasets/motion-sequence-03/README.md)

References: [OpenCV camera model](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html),
[IPPE authors](https://github.com/tobycollins/IPPE). The supplied raw data and exact
model/source snapshots, rather than a simulation alone, support these findings.
