# Offline marker edge-fit experiment

This experiment replaces marker corner refinement, then reuses the mast's
existing pose solver. It does **not** change the running server, camera settings,
calibration, capture threads, block tracking or UDP transmission.

The first physical-image comparison is complete:
[105-image results and limitations](results/105-images-01/README.md).
Linear-light edge-fit improves aggregate stability on the surviving observations,
but rejects additional faces and makes some accepted poses worse. It is an
experimental candidate, not an enabled production feature.

## What the algorithm changes

1. Detect/decode ArUco markers with corner refinement disabled. These coarse
   corners give the initial four edges; edge-fit does not recover undetected tags.
2. Sample intensity profiles across each edge in the original full-resolution
   image. Compare two otherwise identical branches: encoded pixel brightness and
   inverse-sRGB brightness per colour channel. The actual camera transfer function
   is unverified, so the latter is an assumption, not measured sensor linearity.
3. Estimate local black/white levels and find the halfway crossing on each profile.
   Reject weak profiles. Fit four robust lines to the crossing coordinates and
   intersect adjacent lines for refined corners.
4. Account for lens distortion geometrically: undistort coordinates for line
   fitting and project the intersections back to raw-image coordinates. The image
   itself is never unwarped, resized or re-encoded for detection.
5. Reject refinements with insufficient support, excessive residuals, inconsistent
   directions or excessive corner displacement. There is no silent fallback to
   the old corners in this comparison.
6. Pass the resulting corners to the unchanged square pose solver and transform
   into table coordinates. Calculate a block-centre hypothesis 55 mm inward from
   each observed long-face marker. Faces are not fused.

`edge_fit.hpp` contains the algorithm and fixed `Parameters`. `compare.cpp` first
caches the baseline table localization for every frame; all methods then use that
same table pose **within each frame**. Table poses may vary across frames. The
experiment isolates block-marker corners; it does not evaluate replacing table
reference refinement with edge-fit.

Methods in this experiment (unrelated to the saved networking A–F tests):

| Method | Corners |
|---|---|
| A_current | Dataset's configured ArUco refinement |
| B_edge_encoded | Edge-fit using encoded brightness |
| C_edge_linear | Edge-fit after inverse-sRGB conversion |
| D_coarse_control | Coarse corners without additional refinement |

The saved baseline caps `cornerRefinementWinSize` at 5, but OpenCV 4.11 adapts the
actual radius using module size and `relativeCornerRefinmentWinSize=0.01`. Small
markers can use radius 1. This is not a comparison against an assumed fixed
5-pixel window. Parameters were fixed before the first physical-image run;
expected heights were used for scoring, never for fitting or rejecting poses.

## Reproduce locally

Run from the repository root. This was tested with GCC 13 and OpenCV 4.11.0;
Gabriel's local OpenCV CMake directory is `/home/gabriel/opencv-build/build`.
Use the matching installed OpenCV directory on another machine. The LattePanda
used a different version, 4.15.0-dev; equivalence there has not been tested.

```bash
cmake -S testbench/edgefit -B /tmp/mast-edgefit-build \
  -DMAST_SOURCE="$PWD" \
  -DOpenCV_DIR=/home/gabriel/opencv-build/build \
  -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/mast-edgefit-build -j2
ctest --test-dir /tmp/mast-edgefit-build --output-on-failure
python3 testbench/edgefit/run.py \
  testbench/datasets/five-position-benchmark-01 \
  --labels testbench/edgefit/results/105-images-01/labels.json \
  --build /tmp/mast-edgefit-build \
  --output /tmp/mast-edgefit-new-run
```

Choose a new output directory for each run. Python uses the existing testbench
verifier to check every image hash and the complete capture plan before native
replay. Labels associate faces by fixed image-space anchors, never predicted XYZ.
The native executable itself should be invoked through this wrapper for input
verification and source/binary/input provenance.

Outputs include all per-observation successes/failures and corner/edge diagnostics
in `results.jsonl`, aggregate and paired metrics in `summary.json`, XYZ/yaw
mean/SD/min/max in `face-summary.csv`, raw values in `observations.csv`, and an
HTML face table. Pairwise statistics compare exactly the same observations;
availability and rejected observations remain separate explicit results.

Optional enlarged diagnostic crops require Pillow:

```bash
python3 testbench/edgefit/render_examples.py /tmp/mast-edgefit-new-run \
  --dataset testbench/datasets/five-position-benchmark-01
```

These crops use nearest-neighbour enlargement for inspection only. They are never
inputs to detection or scoring.

## Validation and next work

Nine synthetic checks cover blurred edges at different sizes/rotations, known
nonzero lens distortion with a lighting gradient, uniform-image rejection and
invalid-quad rejection. Two reporting tests check paired sample selection and
that insufficient observations do not produce invented zero jitter. Synthetic
success does not establish physical accuracy.

The real dataset has only five frames per static scene. XYZ scatter measures
repeatability, not absolute XYZ accuracy; only known marker/block heights support
an accuracy comparison here. Uncertain normals and pose ambiguity remain visible,
not removed as outliers. See the saved failure examples before changing gates.

Next: review difficult top-face profiles and ambiguous poses, then validate any
adjustment on separate scenes before considering live integration. Ground/height
constraints, multi-face fusion and temporal filtering remain separate experiments.
