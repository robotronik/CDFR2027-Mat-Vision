# Mast vision testbench — investigations and findings

This testbench records what we have explored about mast-camera throughput,
calibration and block-pose accuracy. It also lets us replay the **same saved PNGs**
through several corner detectors and pose solvers. It does not install an
experimental algorithm in the running mast server.

The main finding so far is that depth/pose instability has several plausible
contributors. Recalibration improved table fit, changing the pose solver alone
made little difference on the pilot, and changing corner detection helped some
faces but hurt another. Short vibration tests did not identify table typing as
the dominant cause. None of these tests establishes a universally best camera or
algorithm.

## Cameras and image coverage

| Item | Earlier camera | Newer camera |
|---|---|---|
| Identification | Logitech Logi 4K Stream Edition (`046d:086b`) | ELP-USBGS1200P01-H120, identified over USB as Global Shutter Camera |
| Saved image size used here | 1920 × 1080 | 1920 × 1200 |
| Requested frame rate in those configs | 30 FPS | 90 FPS |
| Horizontal / vertical FOV reported by saved calibration | 79.68° / 50.48° | 115.39° / 89.65° |
| Saved fx / fy | About 1151 / 1145 px | About 607 / 604 px |
| Coverage in our installations | Narrower view; could not cover the whole table in earlier mounting | Wider view; more of the table visible |
| Recorded optical-control state | Older saved dataset reported autofocus off, focus 10, zoom 100 | Pilot reported autofocus 1, focus 384, zoom unsupported; controls were observed only |

FOV values are outputs of the particular saved calibration models, not independent
manufacturer measurements. Camera model names come from hardware/USB identification
in the session. Requested FPS is **not** measured delivered/detection FPS.
The newer image has modestly more pixels but covers a much larger angle: a marker
can occupy fewer useful pixels at a comparable viewing distance. Coverage and
marker-pose precision therefore need to be evaluated together.

The cameras were not swapped under identical mounting, focus, calibration, scene
and OpenCV conditions. These recordings are not a controlled hardware A/B test.
Some old central scenes were quieter, but the old camera also had height bias and
far-field X/Z instability. The wider ELP view alone does not prove that the camera
is the sole cause of the present errors.

### Historical old-camera evidence

A prior offline replay of 360 Logitech PNGs used local OpenCV 4.11.0. Two scenes
with a bare marker lying on the table (true Z = 0) gave:

| Old-camera scene | X SD | Y SD | Z SD | Mean Z |
|---|---:|---:|---:|---:|
| Centre | 1.57 mm | 0.15 mm | 2.43 mm | −30.02 mm |
| Far / top of camera image | 15.80 mm | 0.20 mm | 13.01 mm | −47.97 mm |

The old camera was therefore not free of the X/Z issue. See the
[archived old-camera results](results/old-camera-reference/README.md), including
integrity checks and the limits of comparing those scenes with the newer ELP data.
The 360 older images remain local; they are not added to this package.

## Throughput work already explored

Earlier live Logitech tests started around 5 FPS on an older build, then around
15 FPS with the simplification work. Two driver buffers allowed reception of a
new frame while the previous frame was being decoded; suitable scenes reached
about 30 FPS. A separate capture/decode thread then overlapped camera work with
vision processing. It keeps one decoded waiting frame and replaces it with a
newer frame if processing falls behind. More driver buffers are not more workers,
and additional buffers did not provide a clear benefit in the later trials.

The tested configuration uses two driver buffers and `drain_frames: 0` (no fixed
extra frames deliberately grabbed/discarded at each read). These performance
changes belong to the mast implementation, not to the offline comparisons here.
Throughput remains scene/load dependent: more visible markers can reduce FPS.
For the ELP, the saved quiet/typing probe averaged about 36.7–36.8 detection FPS
with 90 requested; one pilot startup status reported 46.8 FPS. Neither number
establishes sustained 90-FPS detection.

Earlier driver-timestamp age diagnostics were provisional: clock and timestamp
capture-stage semantics were not verified. Higher FPS is not by itself proof of
lower event-to-robot latency. This testbench's saved-image timings are offline
processing costs, not live FPS or network-age measurements.

## Geometry, calibration and region-of-interest checks

- Measured block dimensions were about 320 × 110 × 110 mm. The black marker
  square was 80 mm; table references were 100 mm. We checked these config sizes
  and the 800 / 1800 mm reference-marker centre spacing. No size mismatch was
  found in those checks.
- Intrinsic calibration estimates focal lengths, principal point and distortion.
  Table localization estimates the camera pose relative to the table. Moving
  camera height changes the latter; by itself it does not change lens intrinsics.
  Changed focus, zoom or image mode can require revalidating intrinsics.
- Mostly similar checkerboard orientations produced a poor calibration in one
  ELP trial. Varied board tilts subsequently reduced mean table residual from
  roughly 30 px to 1.49 px, with reported calibration RMS about 0.302 px.
  [Saved calibration comparison](results/calibration-2026-12-03/README.md).
  Better table fit did not eliminate every block height/pose error; low RMS alone
  is not proof of correct independent object poses.
- Synthetic coordinate/solver checks recovered known transforms accurately. We
  did not find evidence of a simple unit/sign/axis-conversion bug explaining all
  observed errors. Synthetic success does not validate physical calibration or
  detected image corners.
- A projected-table ROI with too small a pixel margin clipped upper/near-edge
  block markers even though they were visible. A 150 px margin worked well in
  the tested live setup. This was an image-space ROI issue, not a configured
  maximum physical recognition distance. The saved configs retain their actual
  ROI values; this testbench does not change the live ROI.

Depth errors can also move X in this oblique camera geometry. If the estimated
marker distance changes, its position moves along the camera viewing ray; that
ray has significant table-X and height components. Near the camera centreline,
Y can consequently vary much less than X/Z. In-plane yaw can look stable while
depth is wrong. That is a geometric explanation, not proof of one root cause.

Table localization is still recomputed per frame in the compared baseline.
Intermittent reference visibility may change the common table transform.
Freezing/monitoring table pose remains a possible separate experiment, not a
change silently applied by this testbench.

## Vibration: quiet / typing / quiet

We recorded a stationary flat block with top and side markers visible, for three
short runs: quiet, typing on the table, then quiet again. Each has 40 HTTP snapshots
at about 2 Hz over 20 s. For the upper/top marker, population SD was:

| Condition | X SD | Y SD | Z SD |
|---|---:|---:|---:|
| Quiet 1 | 8.73 mm | 0.42 mm | 8.74 mm |
| Typing | 9.12 mm | 1.05 mm | 9.07 mm |
| Quiet 2 | 7.54 mm | 0.55 mm | 7.54 mm |

Typing did not produce a clear, large increase in X/Z variation in these samples;
instability was already present when quiet. Y variation was higher during typing,
but these short runs do not establish its cause. There was no increase in the
historical capture-failure counter during the probe.

This does **not** rule out vibration under competition conditions. No accelerometer,
controlled amplitude/frequency or robot-impact experiment was used, and 2 Hz
polling does not describe every camera frame. The face association uses fixed
initial reported positions and can fail under very large pose changes. Status
and objects also came from separate HTTP requests. Raw snapshots, the analysis
script and detailed limitations are in the [vibration results](results/vibration-2026-12-10/README.md).

## Pose solver and corner-detector pilot

A detector finds four marker corners in pixels; a pose solver converts them into
3D position/orientation using calibration and marker size. They are separate
stages. Poor/small corners cannot generally be repaired just by changing solvers.

The **40-image ELP pilot** has two stationary one-block scenes, centre and far,
20 PNGs each. Native results used OpenCV 4.15.0-dev. Solver tests reused identical
corners and a table pose per image; corner tests reused the current solver and a
frozen baseline table pose/ROI for each image.

| Experiment | Methods explored | Finding on the pilot |
|---|---|---|
| Pose solver | Current IPPE square; IPPE + LM refinement; iterative solve from scratch; both IPPE candidates logged | LM/iterative changed results only slightly and did not remove the height bias |
| Corner detection | Current configured ArUco; explicit subpixel radius 2 or 3; AprilTag-style detection/refinement | Improvements depended strongly on the face/location; no universal winner |

For example, current centre-top Z was 78.6 ± 11.1 mm (truth 110); IPPE + LM gave
78.3 ± 10.2 mm. AprilTag-style detection gave 109.9 ± 0.8 mm there, but the far top
regressed from current 97.7 ± 5.8 mm to 68.9 ± 24.9 mm, and detections fell from
14/20 to 12/20. Its offline detector pass was also about five times slower in the
single-thread test. This is not a measured live-FPS reduction of the same factor.

The [pilot comparison](results/pilot-2026-12-10/README.md) contains full tables,
missing-detection counts, paired-frame checks, raw outputs and provenance. The
[method guide](docs/methods.md) explains what each algorithm does. No solver or
corner variant was globally installed because of this pilot. OpenCV 4.11 and
4.15 produced different detections on the same saved PNGs, so do not mix versions
when interpreting comparisons.

## Included datasets and current status

| Dataset | Images | Purpose / status |
|---|---:|---|
| [Pilot](datasets/pilot-2026-12-10/README.md) | 40 | Original ELP centre/far images, config/calibration, reviewed face labels; corresponding comparison results included |
| [Extended testbench](datasets/five-position-benchmark-01/README.md) | 105 | 21 complete scenes × 5 PNGs; hashes/dimensions/config snapshots checked; not yet labelled/replayed for method comparisons |

The new recording uses a bare marker, one flat block and three flat blocks
stacked, each at near/middle/far on the camera centreline and top-left, bottom-left,
top-right, bottom-right in the camera image. Its historical folder name retains
`five-position` because the six right-edge scenes were appended later.
The bottom-left three-block stack extended outside the FOV: keep the images and
inspect which faces were visible before counting expected detections. See the
[recording notes](docs/recording-notes.md).

Both datasets include their original numeric calibration/config snapshots so
teammates can replay them without the camera or LattePanda. Their images live in
**one place**, under `datasets/`; results refer to them. Those snapshots do not
replace live mast settings. The 145 PNGs use ordinary Git; there is no LFS
requirement for these individual files. The LattePanda clock was wrong in several
sessions, so original timestamps are preserved; use dataset identity and hashes.

## Reproduction and folder layout

```text
testbench/
  README.md           Investigation history and findings
  docs/               Capture, method definitions, replay and publishing guides
  plans/              Original and extended capture plans
  datasets/           Raw PNGs + original capture metadata + reviewed labels
  results/            Archived comparisons, vibration probe and historical references
  native/             Standalone C++ comparisons
  capture.py          Interactive collection on the LattePanda
  dataset.py          Check/import local recordings without overwriting
  reset_right.py      Recover only right-edge scene attempts, with backups
  bench.py            Verify saved images and run offline replay
  labels.py           Review image-space faces and physical layers
  report.py           CSV/JSON statistics, retaining misses and invalid poses
  tests/              Offline workflow and synthetic checks
```

[Build, label and replay](docs/replay.md) • [Capture protocol](docs/capture.md) •
[Publish this folder](docs/publishing.md).
Generated `build/`, `reports/` and `references/` are ignored. Only this folder needs
to be committed for the testbench; unrelated block/UDP prototypes elsewhere in
the working tree are separate work. Nothing here automatically deploys code,
starts a match or publishes over the network.

## Scoring and remaining work

For flat blocks stacked from the table, marker top heights are 110/220/330 mm and
block-centre/side-marker heights are 55/165/275 mm. A bare marker has Z = 0.
A diagnostic block centre is 55 mm inward along the estimated full 3D face normal.
A wrong normal can therefore give a wrong centre. Label faces/layers from the
images, not predicted heights; compare two faces only within the same physical
block/layer. This does not yet fuse detections into persistent block identities.

No outliers are removed or heights normalized. XY/yaw were not measured, so
variation is repeatability rather than absolute accuracy. Keep detection rates,
reference failures, height bias, variation and inconsistent normals visible.
The 105 images have now been replayed with seven calibration candidates using
fixed raw detections and per-model table poses. The [calibration findings](calibration/docs/findings.md)
show only a small height-error improvement and essentially unchanged jitter.
Five images per scene cannot establish rare-failure rates. Edge-fit corners,
constrained pose fitting, temporal filtering, face fusion and live optical-state
validation remain separate next experiments.

## Calibration and motion study — 15 December 2026

[Calibration study tools and index](calibration/README.md) •
[Findings and proposal status](calibration/docs/findings.md) •
[Offline reproduction](calibration/docs/reproduce.md)

The package includes 120 checkerboard PNGs (100 usable views), standard/rational/
fisheye fits, guarded blocked validation, the 105-image calibration replay, and
motion sequence 3's 150 full-resolution PNGs with timing/focus metadata. The two
earlier block datasets remain in datasets/; they are not duplicated. Raw sequence
1 remains local, and sequence 2 was reported unsuccessful. Filtering has not yet
been evaluated. Machine-local active calibration and production code are unchanged.

## Edge-fit corner refinement experiment

The [offline edge-fit study](edgefit/README.md) includes the first 105-image
comparison, fixed algorithm parameters, per-face XYZ/yaw statistics, rejection
counts and diagnostic crops. Aggregate stability improved, but some top faces
were rejected and some accepted poses became worse. See the
[full measured results](edgefit/results/105-images-01/README.md) before considering
live integration. Production corner refinement is unchanged by that experiment.
