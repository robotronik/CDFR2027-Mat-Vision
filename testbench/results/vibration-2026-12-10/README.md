# Quiet / typing / quiet probe

A stationary flat block had top and side markers visible. Three short recordings
on 10 December 2026 sampled 40 usable HTTP snapshots each, about 2 Hz over 20 s:
quiet, typing on the table, then quiet again. No images or instrumented vibration
measurements were taken in this probe; the saved evidence is API snapshots.

For the initially upper/top marker, population SD in mm:

| Condition | X SD | Y SD | Z SD |
|---|---:|---:|---:|
| Quiet 1 | 8.73 | 0.42 | 8.74 |
| Typing | 9.12 | 1.05 | 9.07 |
| Quiet 2 | 7.54 | 0.55 | 7.54 |

Typing did not produce a clear, large increase in X/Z variation in these samples.
Y variation was larger during typing, but three short recordings do not establish
its cause. Instability was present during both quiet runs. This does **not** show
that vibration is harmless: robot impacts, other frequencies/amplitudes, mounting
changes and frame-to-frame motion were not tested.

Detection averaged about 36.7–36.8 FPS while polling was much slower. The historical
failure counter stayed at 41 throughout all three recordings; it did not increase.
Reference ID 20 was absent from one status snapshot during typing and one during
quiet 2. Because status and objects were read in separate requests, these records
do not prove a same-frame causal relationship between reference changes and poses.

## Reproduction and association limits

Raw snapshots and their original manifests/summaries are under `recordings/`.
The derived CSV/JSON are under `derived/`; input hashes are retained. Run offline:

```bash
python3 testbench/results/vibration-2026-12-10/analyze.py --output /tmp/vibration-review-01
```

The two reported faces are jointly associated to fixed initial XYZ anchors using
minimum summed squared distance, rather than marker ID 13 or row order. The
initially higher reported face corresponds to the upper/top face in this test
setup. This is a positional association for a stationary scene, not independent
image-space identity or measured XYZ ground truth. No outliers are removed.
Very large pose changes could make this association unreliable; raw snapshots
remain available for inspection. The probe does not estimate vibration frequency,
mechanical displacement or every-frame pose statistics.
