# Finish, import and publish later

The current 105-image recording and 40-image pilot are already included locally
under `testbench/datasets/`. The original newer-recording folder name remains
`five-position-benchmark-01`; the stored plan identifies the seven positions.
The original files have passed their saved hash/dimension/input checks. Neither
the LattePanda nor its Wi-Fi network is needed for review, offline replay or Git
preparation. Pushing to GitHub only requires internet access.

The download/import instructions below apply to future recordings or another
machine without the datasets. Do not copy a recording while it is still changing.
The new planned recording must report all 21 scenes complete first.

## Download future recordings and validate on the VM

From the repository root:

```bash
mkdir -p ~/Robotronik/mast-import
scp -r visiontronik@192.168.8.197:~/mast-datasets/five-position-benchmark-01 \
  ~/Robotronik/mast-import/
python3 testbench/dataset.py import \
  ~/Robotronik/mast-import/five-position-benchmark-01 \
  --expected-plan testbench/plans/seven_positions.json
python3 testbench/dataset.py check testbench/datasets/five-position-benchmark-01 \
  --ready --expected-plan testbench/plans/seven_positions.json
```

Use a new empty staging parent for a second download if an earlier transfer was
partial; repeated `scp -r` into an existing directory can leave stale files.
The importer refuses to overwrite an existing repository dataset. It verifies all
planned scenes, registered image hashes, PNG dimensions, config/calibration
snapshot consistency and regular GitHub file sizes before publishing a local copy.
No capture, SSH or Git write occurs inside the importer. It adds `README.md` and
`dataset-info.json` beside the preserved capture files. Image bytes are unchanged.

The extended recording has 105 complete samples; the separate pilot has 40, for
145 PNGs total. The pilot has no `plan.json` and is verified with `bench.py verify`
rather than the planned-recording completeness option.

For future planned recordings, incomplete attempts, if any, are retained
and explicitly counted. Right-side reset backups are stored outside the active
dataset and should stay in the local backup location. No new dataset is claimed
complete until these checks pass.

The snapshot calibration/config inside a dataset is needed to reproduce its
measurements. It does not replace the live mast config/calibration. Machine-local
files under the root `data/` directory remain ignored.

## What belongs in the commit

| Include under `testbench/` | Keep local / ignored |
|---|---|
| Collection, validation, replay and report source code | `build/` binaries and CMake cache |
| Capture plans and tests | `reports/` full generated working outputs |
| Finished dataset PNGs and original capture metadata | `references/` generated label pictures |
| Reviewed `labels.json` beside its dataset | Temporary imports and reset backups |
| Selected reviewed results with provenance and a README | Live machine settings/calibration under root `data/` |
| Documentation | Unrelated unfinished production changes elsewhere in the working tree |

PNGs use ordinary Git here. Each file must fit GitHub's regular-Git size limit;
LFS is optional for these small individual images. The dataset makes cloning
larger; avoid repeatedly replacing originals or committing generated image copies.
See [GitHub's file-size documentation](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-large-files-on-github).

## Review and commit only this folder

Run these **after** the images are imported and checked, on the VM:

```bash
git branch --show-current
python3 -m unittest discover -s testbench/tests -v
git status --short -- testbench
git add -- testbench/
git diff --cached --stat
git diff --cached --name-only
```

The branch should be `fidgeting`. Check the staged filename list; if unrelated
files were already staged, keep them out of this commit. Do not use `git add .`
for this task: other block/UDP prototypes exist elsewhere in this working tree.
The following explicit pathspec commits this folder only:

```bash
git commit --only -m "Add mast pose and corner testbench with image datasets" -- testbench/
```

Push manually when ready:

```bash
git push origin fidgeting
```

No force push or branch merge is part of this workflow. The assistant has not
staged, committed or pushed these files during preparation.
