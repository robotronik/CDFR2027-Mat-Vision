# Recording: five-position-benchmark-01

Dataset ID: `da6bbc06f4ef4f7bbacc4c76098be12a`.

21 complete scenes, 105 verified PNGs; 0 incomplete attempts retained.

Raw images and capture metadata are preserved. `dataset-info.json` is an import summary.

## Scene inventory

| Folder | Kind | Position in camera view | State | Images |
|---|---|---|---|---|
| 001-marker-near_center | marker | near_center | complete | 5 |
| 002-marker-mid_center | marker | mid_center | complete | 5 |
| 003-marker-far_center | marker | far_center | complete | 5 |
| 004-marker-top_left_edge | marker | top_left_edge | complete | 5 |
| 005-marker-bottom_left_edge | marker | bottom_left_edge | complete | 5 |
| 006-block-near_center | block | near_center | complete | 5 |
| 007-block-mid_center | block | mid_center | complete | 5 |
| 008-block-far_center | block | far_center | complete | 5 |
| 009-block-top_left_edge | block | top_left_edge | complete | 5 |
| 010-block-bottom_left_edge | block | bottom_left_edge | complete | 5 |
| 011-stack3-near_center | stack3 | near_center | complete | 5 |
| 012-stack3-mid_center | stack3 | mid_center | complete | 5 |
| 013-stack3-far_center | stack3 | far_center | complete | 5 |
| 014-stack3-top_left_edge | stack3 | top_left_edge | complete | 5 |
| 015-stack3-bottom_left_edge | stack3 | bottom_left_edge | complete | 5 |
| 016-marker-top_right_edge | marker | top_right_edge | complete | 5 |
| 017-marker-bottom_right_edge | marker | bottom_right_edge | complete | 5 |
| 018-block-top_right_edge | block | top_right_edge | complete | 5 |
| 019-block-bottom_right_edge | block | bottom_right_edge | complete | 5 |
| 020-stack3-top_right_edge | stack3 | top_right_edge | complete | 5 |
| 021-stack3-bottom_right_edge | stack3 | bottom_right_edge | complete | 5 |

## Ground truth

Bare marker Z = 0 mm. For flat blocks stacked from the table, layer N has
top marker Z = 110×N mm, side marker and block centre Z = 110×(N−0.5) mm.
XY and yaw were not measured. Label only physically visible faces from the images.

Saved intrinsics/config are replay inputs, not replacements for the live mast settings.
Reported focus/zoom controls were observed, not changed by the collection tool.
Wall-clock dates are retained as reported by the LattePanda and may be incorrect.

## Known capture limitation

For `015-stack3-bottom_left_edge` (`stack3_bottom_left_edge` in the plan), the
operator reported that the stack extended outside the camera field of view.
Keep this scene, but inspect which faces are actually inside the image before
counting expected detections. Out-of-view faces are a coverage limitation, not
a detector miss. Any visible faces can still be assessed normally. No automatic
scene exclusion or height normalization has been applied.

See [recording notes](../../../../docs/recording-notes.md). Method-comparison results
for these 105 images have not yet been generated.

Archive note: the recording-notes link was adjusted for this snapshot location; the original dataset README is unchanged.
