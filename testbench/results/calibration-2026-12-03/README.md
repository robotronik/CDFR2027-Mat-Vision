# Earlier ELP recalibration comparison

These files preserve the previously generated comparison for the three recordings
`height-before-01`, `height-after-01` and `height-after-02`, 40 polling snapshots each.
The second calibration used mostly similar checkerboard orientations. The last
used varied tilts. The operator reported no deliberate camera/lens changes between
them. See `calibration-comparison.json` for the saved intrinsics/config comparison.

Reported mean table residuals were about 13.8 px before, 30.0 px after the poor
recalibration and 1.49 px after the varied-tilt calibration. The last calibration
had fx ≈ 607, fy ≈ 604 and reported calibration RMS ≈ 0.302 px. This substantially
improved the table fit but did not eliminate all object height/pose errors.

`location-summary.csv` groups marker observations spatially. Those groups are
provisional location associations, not persistent blocks or verified face identities.
XY/yaw truth was not measured, and proximity to any allowed height is not a
per-face accuracy score. Raw recordings remain locally under ignored
`data/position-readings`; only their existing analysis is archived here. No new
calibration or hardware test was run to prepare this folder.
