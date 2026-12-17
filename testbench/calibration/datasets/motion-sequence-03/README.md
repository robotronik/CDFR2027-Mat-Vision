# Motion sequence 3 — usable take, captured 15 December 2026

Included at the operator's request: 150 full-resolution 1920×1200 PNGs, about
369 MiB in total including metadata. Original image bytes and capture metadata
are preserved. All 150 hashes match frames.jsonl. The operator approved this
recording; sequence 2 was reported unsuccessful and is not included here.
Sequence 1 remains local rather than being duplicated in this Git package.

| Requested phase | Samples | Approximate request-start times |
| --- | ---: | --- |
| still_A | 50 | 0.001–9.807 s |
| move | 50 | 10.007–19.813 s |
| still_B | 50 | 20.013–29.819 s |

The protocol asked for a flat block untouched for ten seconds, slowly slid
20–30 cm without lifting for ten seconds, then released and left still for ten
seconds. Phase names are operator cues; actual motion onset and occlusion must
be reviewed from images. No measured X/Y trajectory or independent sensor time
is supplied. Temporal filtering has not yet been evaluated on this recording.

session.json, config.json and intrinsics.json contain exact captured settings.
frames.jsonl links every PNG to its hash, request times, before/after status and
focus reading. Reported focus stayed 425 in all 150 samples; autofocus reported
1. This is a stable control readout, not proof of mechanically fixed optics.
Panda calendar timestamps were wrong; relative timing uses its monotonic clock.

The mean sample interval is ~200.12 ms (about 5 Hz). PNG requests bracket the
server's cached-frame copy, not exposure. Status counters come from separate
HTTP calls, not exact image IDs. PNG encoding/API work influences sampling.
This data supports initial smoothing tests, not a 90-FPS latency benchmark.

Capture uses the existing mast server; there is no second VideoCapture or camera
control change. PNG storage adds no further lossy compression, but the camera's
MJPG source already contains JPEG compression. No smoothing, height snapping,
block tracking or decision logic is applied to these files.

```bash
python3 testbench/calibration/verify_recordings.py testbench/calibration/datasets/motion-sequence-03
```
