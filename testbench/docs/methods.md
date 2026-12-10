# Algorithm comparisons

The detector finds four marker corners in image pixels. The pose solver uses
those corners, physical marker size and camera intrinsics to estimate marker
translation and rotation. The table references define the camera-to-table
transform. Marker centre XYZ and yaw are then expressed in the table frame.

The corners and pose are different stages: changing a solver does not repair
incorrectly located corners. Both stages can be sensitive to small/distant marker
images, blur, calibration errors and the two-solution ambiguity of a planar square.
A lower pixel reprojection error alone does not establish a correct physical pose.

## Solver experiment

One baseline detection and table localization per image are reused across solvers.
The saved image, calibration, marker size, corners, table pose and ROI are fixed.

| Method | What changes | Reason for testing |
|---|---|---|
| `A_current` | Calls mast `solve_tag_pose`: `SOLVEPNP_IPPE_SQUARE`, iterative fallback if it fails | Reproduce the current implementation |
| `B_IPPE_LM` | Initialize from A, then `solvePnPRefineLM` | See whether nonlinear reprojection refinement improves pose stability/height |
| `C_iterative` | `SOLVEPNP_ITERATIVE` from scratch | Compare a different pose-estimation path on identical corners |
| `candidate_0`, `candidate_1` | Log both IPPE square candidates | Inspect planar ambiguity; these are diagnostics, not a physical selection rule |

OpenCV orders the IPPE candidates by its reprojection criterion. Candidate zero
is the first returned solution; this does not guarantee physically correct height
or normal. LM minimizes the image reprojection objective; it does not add a height,
contact or block-shape constraint. No temporal filtering or height snapping is
applied. Failed/behind-camera solutions remain visible in the reports.

## Corner experiment

The baseline table localization and ROI are computed once for each image, cached,
and reused. Every variant uses the mast's current pose solver. Alternative object
corners do not alter table-reference corners in this experiment.

| Method | What changes | Detail |
|---|---|---|
| `A_current` | Existing configured ArUco detection/refinement | Retains the saved configuration, including its refinement settings |
| `B_subpix2` | Detect unrefined ArUco corners, then explicit `cornerSubPix` | Radius 2, a 5 × 5 search window; only ID 13 corners refined |
| `C_subpix3` | Independently refine the same raw detections | Radius 3, a 7 × 7 search window; does not start from B |
| `D_apriltag` | `CORNER_REFINE_APRILTAG`, ArUco3 disabled | AprilTag-style detection/refinement with the same printed ArUco dictionary |

D changes more than a corner-refinement window. The same ArUco markers are used;
it does not require replacing them with printed AprilTags. Bigger refinement
windows are not automatically better, especially when adjacent borders/cells are
only a few pixels apart. Missing detections must be compared alongside pose error.

A/B/C names belong to their experiment; corner B is not solver B.

## Marker, block centre and orientation

Raw poses describe the marker centre, not the block centre. For a marker centred
on a large 320 × 110 mm face, the diagnostic block centre is calculated as
`marker_position - 55 mm * outward_normal`. The normal comes from the full 3D
rotation, not yaw alone. This is a geometric candidate; a wrong estimated normal
can produce a wrong centre. Two faces of one stationary block should give
compatible centres, so the report checks their agreement within the same manually
labelled physical layer. It does not merge faces into a persistent block tracker.

| Physical face | Known height when blocks are flat and stacked without gaps |
|---|---|
| Bare marker flat on table | 0 mm |
| Top face, layer N | 110 × N mm |
| Side face, layer N | 110 × (N − 0.5) mm |
| Block centre, layer N | 110 × (N − 0.5) mm |

Layers are counted from the table: 1, 2, 3. Do not score a diagnostic block centre
for a loose marker. Do not label hidden faces as visible. Full marker rotation,
normals, camera rvec/tvec and yaw are retained in new native results; yaw does not
represent all three rotational degrees of freedom.

## Fair comparison and limits

- Replay identical PNGs with the same calibration and OpenCV build. Version changes
  have changed detection counts on this dataset; record them, do not mix results.
- Label face identity from image coordinates and physical layer, never predicted Z.
  The initial anchor proposals use all frames, so a face missing in frame 1 can
  still be labelled. Review merged/split/missed proposals before scoring.
- Retain all frames. Reference failures and missing/invalid detections stay in the
  denominator. Compare pose changes on shared valid frames as well as overall rates.
- Report signed/absolute height error, XYZ variation, circular yaw mean/SD,
  min/max, normal consistency and same-block centre agreement. XY/yaw truth was
  not measured, so their variation is not absolute XY/yaw accuracy.
- No outlier removal, normalization, smoothing or physical-pose selection is applied.
  Five frames per scene cannot characterize rare failures reliably.
- Offline timings use one OpenCV thread and are not live FPS. Solver B includes A's
  initialization; corner B/C each include the shared raw detection cost. Shared
  table localization and other pipeline work are outside individual method timings.

See the [pilot results](../results/pilot-2026-12-10/README.md). They justified a
broader testbench, not a global replacement of the production solver/detector.
