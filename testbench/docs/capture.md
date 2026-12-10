# Capture protocol

Run collection on the LattePanda, through an SSH terminal. The running mast server
owns the camera; `capture.py` uses its localhost HTTP API and does not open a second
capture device. Keep camera position, optics, calibration and lighting unchanged
throughout the dataset. Keep reference markers 20–23 visible and remove unrelated
ID 13 markers. Keep each scene stationary while its five images are saved.

The script observes focus/zoom controls; it never changes focus, exposure or
calibration. Reported autofocus is not assumed locked. Unsupported controls are
stored as null. A reported optics/config/calibration change prevents continuing
the same dataset; use a new recording after resolving it.

## Current running collection

The server and capture script already running on the LattePanda do not need to be
restarted because of local repository organization. The copied collection tool is
`~/mast-testbench-capture/capture.py`; output is
`~/mast-datasets/five-position-benchmark-01`.

To resume after stopping the capture prompt, run **on the LattePanda**:

```bash
python3 ~/mast-testbench-capture/capture.py capture \
  --output ~/mast-datasets/five-position-benchmark-01 \
  --plan ~/mast-testbench-capture/plans/seven_positions.json --extend-plan
```

The extension preserves original scene definitions and saves the previous plan
in `plan-history`. It appends scenes only; edits/reordering of old scenes and
changes to capture parameters are rejected. Once extended, keep using the
seven-position plan. Completed scenes are skipped; partial attempts remain saved
and are retried in new numbered folders.

## Scene order

| Number | Type | Position as seen by the camera |
|---|---|---|
| 1–5 | Bare marker | Near centre, middle centre, far centre, top-left, bottom-left |
| 6–10 | One flat block | Same original five positions |
| 11–15 | Three-block stack | Same original five positions |
| 16–17 | Bare marker | Top-right, bottom-right |
| 18–19 | One flat block | Top-right, bottom-right |
| 20–21 | Three-block stack | Top-right, bottom-right |

These positions are placement instructions, not measured table-coordinate XY
truth. Numbering above assumes no failed attempts; actual folder IDs can differ.

Arrange the requested scene and type `next`. Remove hands during the two-second
countdown. Five clean PNGs are requested at least 0.2 s apart. `list` shows progress;
`quit` stops collection. No images are overwritten when resuming.

## Start a new collection from repository tools

On the LattePanda, prepare a separate clean-image server config. Use the actual
project directory and its current good configuration; these example paths match
the present experimental installation:

```bash
python3 testbench/capture.py prepare \
  --project ~/CDFR2027-Mat-Vision-block-test \
  --base-config config/global-shutter-height-test-02.json
```

This retains camera settings and the existing calibration, disables drawing and
block publishing in `config/testbench-capture.json`, and preserves original files.
It does not start/stop a server. An existing target config with different contents
is rejected. Stop the old server with Ctrl+C in its terminal before starting one:

```bash
cd ~/CDFR2027-Mat-Vision-block-test
./build/matvision-server --config config/testbench-capture.json --autostart
```

Then, from a second SSH terminal, using the repository path containing `testbench`:

```bash
python3 testbench/capture.py capture \
  --output ~/mast-datasets/NEW_RECORDING_NAME \
  --plan testbench/plans/seven_positions.json
```

Collection pauses detection during each scene and restores its previous mode.
Camera capture continues. The separate clean-image config keeps drawing disabled
until the server is restarted with its usual configuration.

## Recorded metadata

Each scene contains raw PNGs and `case.json`; the dataset contains `session.json`,
`plan.json`, config/intrinsics/initial-status snapshots and optional plan history.
Image SHA-256, dimensions and bracketing server frame counters are retained.
Counters do not provide exact sensor timestamps. The LattePanda clock has reset in
previous sessions; do not infer recording order or correctness from file dates.
Use scene IDs, session identity and hashes. Copy finished recordings only after
collection exits; see [publishing](publishing.md).

## Retake only corrupted/deleted right-side captures

Deleting PNGs alone does not reset completion; the collector uses `session.json`.
Exit the capture prompt first, leaving the mast server running. On the LattePanda,
run the reset helper (copied there separately if using the minimal capture bundle):

```bash
python3 testbench/reset_right.py ~/mast-datasets/five-position-benchmark-01
python3 testbench/reset_right.py ~/mast-datasets/five-position-benchmark-01 --apply
```

The first command previews. `--apply` archives remaining right-side attempt folders
and session/plan backups in a sibling `five-position-benchmark-01-reset-backups/`
folder, then removes only those attempts from the active session list. First-fifteen
scenes/images and the extended plan are preserved. Missing files cannot be recovered,
but their completion entries are reset. Resume using the seven-position command
above to retake marker top-right/bottom-right, block top-right/bottom-right and stack
top-right/bottom-right. No server restart or rebuild is needed. This helper is not
a general-purpose delete/reset command for other scenes.
