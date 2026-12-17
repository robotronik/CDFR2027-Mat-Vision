# Read-only focus check and timed motion sequence

Run on LattePanda, with the existing clean-image mast server running (for example
config/calibration-study.json). No other VideoCapture, camera control setter,
server start/stop, calibration change or daemon is used. Python standard library
only. The helper exits after the requested interval and closes its read-only
V4L2 file descriptor and HTTP requests. It does not kill the existing mast server.

From the VM, copy focus_motion.py to /tmp/mast-focus-motion.py on the Panda.

```bash
python3 /tmp/mast-focus-motion.py focus --seconds 10
python3 /tmp/mast-focus-motion.py record --output ~/mast-motion/sequence-01
```

Focus prints VIDIOC_G_CTRL readings and VIDIOC_QUERYCTRL ranges/flags. Values are
driver units, not millimetres. A null/error means unsupported/unreadable, not
zero. focus_auto=1 reports enabled; =0 reports disabled. Different reported
focus values suggest a control-state change, not proof of optical focal-length
change. Constant reported values do not prove mechanically/optically stable
focus. Do not copy the old number 384 into the new session automatically.
No autofocus lock is performed by either command. Decide about a deliberate
lock only after seeing the live controls and checking focus at working distance.
A changed optical state can require new calibration and independent validation.

For motion, place one flat block with top and side tags visible near the middle
of the table. Keep table and camera stationary. Press Enter; a 5-second countdown
starts. Follow terminal cues: 10 s untouched, 10 s sliding slowly roughly 20–30 cm
without lifting, then 10 s released and untouched. Keep reference tags uncovered.
Prefer sliding the block rather than taking hold of camera/mast. Covering a tag
with a hand is visible occlusion, not a position measurement failure.

Default sampling is at most 5 PNG snapshots/s, full-resolution and without
further JPEG encoding or resizing. Expected space roughly 0.4–1 GB for 30 s at
1920×1200, depending on scene/compressibility. JPEG camera input remains JPEG
at the source; PNG does not restore lost camera detail. Slow PNG/API requests
lower actual sampling; there are no catch-up bursts. Actual timing is recorded.
This supports initial offline smoothing studies, not assessment of full-rate
90 Hz filters or end-to-end sensor latency.

The server still owns the camera. Snapshot endpoint clones its latest processed
frame and saves PNG. The helper requires draw=false and refuses an existing
output folder to preserve earlier recordings. It checks camera status, image
size/header and frame counter progression, retaining partial data on network
failure/interruption. Files are created on the LattePanda under the chosen
new output folder: config.json, intrinsics.json, session.json, frames.jsonl and
frames/*.png. Match publishing/calibration must not be running concurrently.

Timing uses time.monotonic on that Panda. Request start/end bracket the cache
copy, not sensor exposure. Status before/after are separate HTTP calls, not exact
image/frame IDs; PNG metadata must not be represented as precise sensor timing.
Requested motion phases are cues, not measured movement onset. Review the images
before fitting or evaluating a filter. Focus readings are logged throughout,
including changes, rather than silently aborting when autofocus responds.

The three fake-API tests check successful recording/timing metadata, no server
mode-change requests, existing-data/overlay refusal, and partial-data retention
on simulated network failure. They do not prove live hardware operation.
