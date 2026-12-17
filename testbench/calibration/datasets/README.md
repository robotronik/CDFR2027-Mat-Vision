# Raw recordings included with the calibration study

| Folder | Images | Purpose |
| --- | ---: | --- |
| [elp-free-01](elp-free-01/README.md) | 120 PNGs, 100 usable views | Checkerboard calibration and validation |
| [motion-sequence-03](motion-sequence-03/README.md) | 150 PNGs at ~5 samples/s | Still / moving / still sequence for later temporal-filter experiments |

Raw PNGs are kept in these folders; do not make a new copy for each algorithm.
The earlier 105-image block benchmark and 40-image pilot are already under
../../datasets/. Their originals are not duplicated here. Config/calibration
snapshots accompany each recording for reproducible offline use. They do not
replace a machine's active camera calibration. Calendar timestamps from the
LattePanda may be wrong; recorded image hashes and monotonic sample times matter.

Sequence 1 remains local. The operator reported sequence 2 unsuccessful; it also
remains local. Only sequence 3's raw motion frames are part of this package.
