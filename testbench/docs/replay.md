# Offline build, labels and reports

Run replay after importing a finished recording. No camera or network connection
is opened. The Python scripts use the standard library. The C++ tools compile
with C++17, CMake, the mast's vendored JSON library and OpenCV including ArUco.
Use the same OpenCV build as the live mast when assessing its behaviour. Native
pilot results used 4.15.0-dev; local workflow validation also used 4.11.0, whose
image detections differ. Version identity matters even when the PNGs are identical.

All commands below start at the repository root in an Ubuntu terminal.

## Build and check

```bash
cmake -S testbench -B testbench/build -DCMAKE_BUILD_TYPE=Release \
  -DOpenCV_DIR=/path/to/your/opencv/build
cmake --build testbench/build -j2
ctest --test-dir testbench/build --output-on-failure
```

On the present LattePanda the OpenCV path is `/home/visiontronik/build`. On the
current VM it is `/home/gabriel/opencv-build/build`. Use the one on the machine
where the command runs. A LattePanda source path does not exist inside the VM.
`MAST_SOURCE` defaults to this repository; override it to compare another checkout:

```bash
cmake -S testbench -B testbench/build -DCMAKE_BUILD_TYPE=Release \
  -DMAST_SOURCE=/path/to/mast/source -DOpenCV_DIR=/path/to/opencv/build
```

The standalone targets compile only `aruco.cpp`, `table.cpp`, `geometry.cpp` and
`logger.cpp` plus the comparison code. They do not depend on unfinished block
tracking/UDP changes. Rebuild after source changes. The synthetic checks validate
transforms/solver recovery and independent corner refinements; they do not prove
physical camera accuracy. Python tests use fake API data and temporary files.

## Replay pose solvers

```bash
python3 testbench/dataset.py check testbench/datasets/five-position-benchmark-01 \
  --ready --expected-plan testbench/plans/seven_positions.json
python3 testbench/bench.py solvers testbench/datasets/five-position-benchmark-01 \
  --output testbench/reports/solvers-01 --require-plan-complete
```

Each output folder must be new. No earlier result is overwritten. `results.jsonl`
retains each frame's detected faces, corners, table pose, errors and solver poses.
New runs record OpenCV, input snapshots and source/binary hashes. Git HEAD alone
is not proof of the source used when a working tree has uncommitted changes.
Keep the source unchanged between build and replay; provenance source hashes are
a record of files present at replay time, not a reconstruction of an older binary.

## Review face labels

```bash
python3 testbench/labels.py init testbench/datasets/five-position-benchmark-01 \
  --results testbench/reports/solvers-01
```

This creates dataset `labels.json` and SVG face references under the ignored
`testbench/references/` folder. Proposals use image positions across all frames,
not predicted XYZ. Inspect the images before assigning types. `face_1` does not
mean top face, nor a persistent physical block ID.

For each visible face, use `bare`, `top`, `side` or `ignore` (unrelated marker).
For blocks, assign its physical layer counted from the table. Example only:

```bash
python3 testbench/labels.py set testbench/datasets/five-position-benchmark-01 \
  --scene 006-block-near_center --face face_1 --type top --level 1
python3 testbench/labels.py review testbench/datasets/five-position-benchmark-01 \
  --scene 006-block-near_center
```

Use IDs actually present in your dataset; failed/reset attempts can change folder
numbers. Review every scene. The known heights come from physical layer/type,
never a solver's predicted height. A single block is layer 1; the upper block of a
three-block stack is layer 3.

Close/flickering markers can produce merged or split proposals. Correct anchors
in `labels.json`, mark spurious proposals `ignore`, and add a face missed in every
baseline frame using its manually inspected image coordinates:

```bash
python3 testbench/labels.py add testbench/datasets/five-position-benchmark-01 \
  --scene SCENE_ID --face new_face --reference-file frame-001.png --x PIXEL_X --y PIXEL_Y
```

Then assign its type/layer and review the scene. Hidden faces are not expected
detections. Failure to label a physically visible face would make missed-detection
rates optimistic. Label matching is an 8-pixel gate within a stationary scene,
not a block tracker.

```bash
python3 testbench/labels.py check testbench/datasets/five-position-benchmark-01
```

## Replay corners and summarize both experiments

```bash
python3 testbench/bench.py corners testbench/datasets/five-position-benchmark-01 \
  --output testbench/reports/corners-01 --require-plan-complete
python3 testbench/report.py testbench/datasets/five-position-benchmark-01 \
  testbench/reports/solvers-01 --output testbench/reports/solver-summary-01
python3 testbench/report.py testbench/datasets/five-position-benchmark-01 \
  testbench/reports/corners-01 --output testbench/reports/corner-summary-01
```

Reports produce `summary.json`, detailed `poses.csv` and `height-summary.csv`.
Missing/invalid detections and failed table frames remain in the denominators.
Paired comparisons use frames where both methods have valid poses; overall counts
remain separate. Same-block centre agreement compares labelled faces of the same
physical layer, not different blocks in a stack. XY/yaw variability is not absolute
accuracy. Yaw mean/SD use circular statistics; raw extrema can cross ±180°.

Generated results stay ignored under `reports/`. When a run is reviewed, copy its
selected CSVs, summary and manifest/provenance into a named folder under `results/`,
with the dataset ID, method definitions, OpenCV version and limitations in a README.
Keep the original raw replay output locally. No method is selected automatically
and nothing is installed in the running server.

## Replay the included 40-image pilot

The pilot already has reviewed labels and is a legacy interactive recording with
no `plan.json`. After building with the desired OpenCV version, run:

```bash
python3 testbench/bench.py verify testbench/datasets/pilot-2026-12-10
python3 testbench/bench.py solvers testbench/datasets/pilot-2026-12-10 \
  --output testbench/reports/pilot-solvers-01
python3 testbench/bench.py corners testbench/datasets/pilot-2026-12-10 \
  --output testbench/reports/pilot-corners-01
python3 testbench/report.py testbench/datasets/pilot-2026-12-10 \
  testbench/reports/pilot-solvers-01 --output testbench/reports/pilot-solver-summary-01
python3 testbench/report.py testbench/datasets/pilot-2026-12-10 \
  testbench/reports/pilot-corners-01 --output testbench/reports/pilot-corner-summary-01
```

Do not use `--require-plan-complete` for the older pilot. Its recorded image hashes
and two complete 20-image scenes are verified instead. The archived results used
OpenCV 4.15.0-dev; a different version can change detections/poses. Offline replay
needs neither the LattePanda nor a network connection.
