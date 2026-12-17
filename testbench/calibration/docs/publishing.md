# Local GitHub preparation

Only testbench/README.md and testbench/calibration/ belong to this research
package. Root production/block/UDP prototypes in the working tree are separate
work. Do not use git add . for this commit. No source was deployed, no branch was
merged, and no active machine calibration was replaced by preparing these files.

Included raw data: 120 checkerboard PNGs and motion sequence 3's 150 PNGs.
The 105-image block benchmark and 40-image pilot are already tracked under
../../datasets/ and are not duplicated. Sequence 1 and the operator-rejected
sequence 2 remain in the local mast-import directory. Generated previews are
standalone shareable artifacts, not additional captured calibration views.

The new raw data is about 662 MiB before Git compression; results/previews add
about 44 MiB. Individual files are far below 100 MiB and the PNGs use ordinary
Git attributes without LFS. Capture metadata and candidate numerical intrinsics
are part of reproducibility; ignored root data/ machine files stay excluded.
Temporary builds, caches, ZIP exports and unreviewed output folders stay ignored.
No motion filtering results are claimed yet.

From the repository root on fidgeting, after reviewing the prepared package:

```bash
git branch --show-current
git add -- testbench/README.md testbench/calibration
git diff --cached --stat
git diff --cached --name-only
git commit -m "Add calibration study, block replay results and motion sequence 3"
git push origin fidgeting
```

The user performs commit/push. Inspect the cached names before committing; they
should all be under the two explicit paths above. If unrelated files were already
staged by someone else, review those separately instead of including them blindly.
README files identify approximations, optical/OpenCV mismatches, failures and
experiments still to be done. Raw files and measured outputs are preserved.
