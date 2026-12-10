# Historical Logitech replay reference

These are previously generated local OpenCV **4.11.0** replay outputs for
`data/heights-01`, the older Logitech recording: 18 scenes and 360 PNGs. The
integrity report records all 360 matching saved hashes and valid PNG structure/
compression. The images remain in that local ignored dataset; the 360 historical
images are **not** added to this package. The 40-image ELP pilot and new 105-image
ELP dataset are included separately under `testbench/datasets/`.

For two single bare-marker scenes (expected Z = 0), previously reported results:

| Scene | X SD | Y SD | Z SD | Mean Z |
|---|---:|---:|---:|---:|
| `001-marker-center` | 1.57 mm | 0.15 mm | 2.43 mm | −30.02 mm |
| `002-marker-top` (far) | 15.80 mm | 0.20 mm | 13.01 mm | −47.97 mm |

Thus the old camera also showed depth bias and coupled X/Z variation; it was not
perfectly stable at every position. It was quieter in some central observations.
This is **not a controlled old/new camera comparison**: mounting height/view,
calibration, scene, optical state and OpenCV version differ from the ELP pilot.
No claim that one model is universally more accurate follows from these numbers.

`results.jsonl`, `summary.json` and `marker-summary.csv` retain the historical
observations. `integrity.json` is the earlier image-integrity audit. Input config,
intrinsics and session snapshots are retained with `input-` prefixes. `provenance.json`
records the source dataset identity and output hashes. No old-camera replay was
rerun and no camera was accessed when archiving these files.

XY and yaw truth were not measured. Marker statistics from scenes containing
multiple visible faces must not be interpreted as physical block-centre accuracy.
