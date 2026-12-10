# Current recording notes

Recording folder: `five-position-benchmark-01` (extended seven-position plan).
These are operator reports, not conclusions from image replay.

## Collection status

On 10 December 2026 the operator reported finishing collection. The imported
recording has now passed the extended-plan completeness, recorded SHA-256,
PNG dimensions and config/intrinsics consistency checks: **21 complete scenes,
105 PNGs, 1920 × 1200, no incomplete attempts**. The imported original files also
match the downloaded staging copy byte-for-byte. This checks stored-file integrity;
it is not a physical pose-accuracy or full image-decoding test.

Dataset ID: `da6bbc06f4ef4f7bbacc4c76098be12a`.
Imported folder: `testbench/datasets/five-position-benchmark-01`.
The 105-image recording has not yet been replayed/labelled for method comparison;
results already archived under `results/pilot-2026-12-10` belong to the earlier
40-image pilot only.

## Bottom-left three-block stack: field-of-view limitation

For planned scene `stack3_bottom_left_edge`, the operator reported that the stack
extended outside the camera field of view. The extent and affected faces have not
yet been checked in the saved PNGs. Keep these images and this note.

When reviewing labels and results:

- Inspect which faces are actually inside the image and readable.
- Distinguish an outside-image face from a visible face the detector missed.
- Keep this scene identified as a coverage limitation; do not silently count
  out-of-view faces as detector misses or use them to judge pose accuracy.
- Retain and assess any visible faces normally. Do not discard the entire scene
  just because some faces may be outside the image.

## Right-side captures

The operator reported deleted/corrupted right-edge images and requested retaking
only those six scenes. The active imported session now includes the six right-edge
scenes as complete, with five hash-checked PNGs each. The reset helper preserves
the original fifteen scenes and keeps any archived right-side attempts outside
the active dataset. The sibling reset-backup folder is not part of this import.

Raw PNGs and original capture metadata remain unchanged. The field-of-view note
is also recorded in the imported dataset README for later labelling/review.
