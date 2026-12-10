# Recorded image datasets

Two recordings are included, with **145 PNGs total**:

| Dataset | Images | Status |
|---|---:|---|
| [pilot-2026-12-10](pilot-2026-12-10/README.md) | 40 | Two older ELP scenes, 20 images each; original input for the archived solver/corner comparison; reviewed face labels included |
| [five-position-benchmark-01](five-position-benchmark-01/README.md) | 105 | Extended 21-scene recording, 5 images each; import verified; comparison analysis still pending |

The newer folder keeps its original five-position name; `plan.json` records the
right-edge extension. The older pilot predates planned capture and has no
`plan.json`. Verify it using `bench.py verify` without `--require-plan-complete`.
Each dataset contains its own original calibration/configuration inputs and image
hashes. Image bytes have not been altered. Keep only one image copy per dataset.

```text
five-position-benchmark-01/
  README.md                 Scene inventory generated at import; add physical notes here
  dataset-info.json         Counts and snapshot hashes generated at import
  session.json              Original dataset ID, capture signature and scene attempts
  plan.json                 Active extended capture plan
  plan-history/             Earlier plan preserved when right edges were added
  config.json               Saved runtime configuration for replay
  intrinsics.json           Calibration used for these PNGs
  initial-status.json       Initial server status, retained as recorded
  001-marker-near_center/
    case.json               Image names/hashes, scene metadata and height assumptions
    frame-001.png           Raw full-resolution image without detection overlays
    ...
  ...
  labels.json               Added after manual face/layer review
```

Names and counts inside each scene are authoritative; failed/reset attempts can
change numbering. Keep PNGs and original capture metadata unchanged. Reset backups
remain outside this folder. New derived image copies and full working reports
belong under ignored `references/` and `reports/`, not beside the raw images.

Use [`dataset.py`](../dataset.py) to import/check recordings; see
[publishing](../docs/publishing.md). A dataset's calibration/config snapshots are
versioned so offline replay can work on another machine. They are separate from
ignored live-machine files under the repository root `data/` folder.
