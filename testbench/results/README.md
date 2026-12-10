# Recorded investigations and reviewed results

Each subfolder identifies its data source, method, software version where known
and limitations. These experiments were run at different times and are not a
single controlled camera comparison.

| Folder | Evidence / purpose |
|---|---|
| [pilot-2026-12-10](pilot-2026-12-10/README.md) | Native OpenCV 4.15.0-dev solver/corner comparisons on 40 ELP PNGs; original images and inputs are included separately under `datasets/pilot-2026-12-10` |
| [vibration-2026-12-10](vibration-2026-12-10/README.md) | Quiet/typing/quiet API snapshot recordings, analysis script and statistics; no images were recorded for this probe |
| [old-camera-reference](old-camera-reference/README.md) | Earlier OpenCV 4.11.0 Logitech replay outputs and image-integrity audit; 360 historical input PNGs remain local, not bundled |
| [calibration-2026-12-03](calibration-2026-12-03/README.md) | Earlier ELP recalibration comparison; mostly similar board views versus varied tilts |

The separate 21-scene / 105-image recording is included under `datasets/` but has
not yet been labelled/replayed for method comparisons. Do not attribute pilot
results to it. Full new working output belongs under ignored `testbench/reports/`
until reviewed; selected results can then be added here with their provenance.

Offline timings are not live FPS. XY/yaw truth was not measured. Keep missing
faces and failed reference frames visible when interpreting pose statistics.
