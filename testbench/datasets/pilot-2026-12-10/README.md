# Pilot image dataset — 10 December 2026

**40 original PNGs:** one flat block at the centre, then one farther away, 20 images
per scene. Dataset ID: `8b4db97a6b494664b4d36c5264f37467`.
The corresponding native OpenCV 4.15.0-dev solver/corner comparison is under
[results/pilot-2026-12-10](../../results/pilot-2026-12-10/README.md).

Raw PNGs, per-scene `case.json`, `session.json`, `config.json`, `intrinsics.json`
and `initial-status.json` are copied unchanged from the earlier local recording.
`labels.json` contains manually reviewed top/side image anchors and physical layer
1. The far top face is anchored from frame 2 because it was not detected in frame
1 by the native baseline. `dataset-info.json` records validation/import provenance.
No capture plan has been retroactively invented: this older interactive recording
predates the planned 21-scene capture.

Camera: ELP-USBGS1200P01-H120, 1920 × 1200. Black square marker: 80 mm; references:
100 mm; block: 320 × 110 × 110 mm. Marker top truth 110 mm; side truth 55 mm;
block-centre truth 55 mm. XY/yaw were not measured. Optical controls were observed,
not changed, and reported autofocus was 1; this was not a focus-locked experiment.
The October timestamps in original metadata came from the incorrect LattePanda
clock and are preserved as recorded.

From the repository root, offline hash verification and replay:

```bash
python3 testbench/bench.py verify testbench/datasets/pilot-2026-12-10
python3 testbench/bench.py solvers testbench/datasets/pilot-2026-12-10 \
  --output testbench/reports/pilot-solvers-01
python3 testbench/bench.py corners testbench/datasets/pilot-2026-12-10 \
  --output testbench/reports/pilot-corners-01
```

Build the native tools first as described in [replay](../../docs/replay.md), using
the same OpenCV build when comparing to the archived native results. Do not pass
`--require-plan-complete` for this legacy pilot: it has no `plan.json`. Hashes,
PNG dimensions and input consistency have been verified; none of that guarantees
pose accuracy. No image bytes were changed when adding the dataset to the repo.
