# ELP checkerboard collection, 15 December 2026

120 PNG attempts at 1920×1200; 100 usable views, 20 without detected checkerboard.
Board: 7×10 squares = 6×9 internal corners, square size 25.8 mm. All original
photos, native detection sidecars and study.json are retained byte-for-byte.
The earlier collection had 87 attempts / 67 usable views; 33 further close photos
were accepted. All 120 raw image hashes are distinct. Total PNG size is 307.5 MB
(decimal), about 293 MiB.

study.json contains saved corners, config, initial intrinsics and reported optics.
frames/ contains original PNGs and inspection JSONs. study-history/ preserves
metadata before recovery of spacing-rejected views. Some native inspection
sidecars retain an original spacing rejection; final acceptance is in study.json.

Every fifth usable view was reserved for validation: 80 fit / 20 validation.
This split was not randomized. A separate five-fold consecutive-block validation
excluded neighbouring captures from training; see ../../docs/findings.md.
Small-cell candidates were retained after the former 8-pixel cutoff was relaxed;
acceptance does not establish subpixel accuracy.

Reported focus was 425 with autofocus enabled. Earlier block images report 384;
identical optical conditions cannot be asserted. The Panda clock was unreliable.
Camera/lens settings and resolution must match for deployment validation.

The temporary .capture.lock was excluded. Builds and currently running capture
state are not part of this dataset. No active mast settings are changed by
checking out these files.

Verify all PNG hashes from repository root:

```bash
python3 testbench/calibration/verify_recordings.py testbench/calibration/datasets/elp-free-01
```
