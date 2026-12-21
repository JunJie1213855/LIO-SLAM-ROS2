<h1 align="center">ELite++</h1>
<p align="center">
  <b>Efficient lifelong LiDAR mapping via window-based registration and Voxel Ratio Maps</b><br>
  an extension of <a href="https://github.com/dongjae0107/ELite">ELite</a> (ICRA 2025)
</p>

ELite++ keeps a clean static map over repeated LiDAR sessions. Each new session is aligned to
the current lifelong map without an initial guess, cleaned of dynamic objects with voxel
hit / exposure statistics, and merged into a compact Voxel Ratio Map that accumulates
evidence across sessions.

<p align="center">
  <img src="assets/pipeline.svg" width="100%" alt="ELite++ pipeline">
</p>

| Stage | Idea | Code |
|---|---|---|
| Registration | Cut the new session into windows of consecutive scans, globally match each window to the previous map with [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher), trust windows with high fitness, interpolate the rest. | [`elitepp/registration.py`](elitepp/registration.py) |
| DOR statistics | Per voxel: hits (points inside) and exposure (rays passing through). Ground voxels from normal-based anchors. | [`elitepp/dor/stats.py`](elitepp/dor/stats.py) |
| DOR classification | Stability ratio R = hits / max(hits, exposure), refined by clustering, floating-fragment removal, ground columns, smoothing, bottom-residue removal and probabilistic recovery. | [`elitepp/dor/classify.py`](elitepp/dor/classify.py) |
| Integration | Statistics of all sessions are summed into one Voxel Ratio Map; previous lifelong points and new points are re-classified with it. | [`elitepp/voxel_map.py`](elitepp/voxel_map.py), [`elitepp/pipeline.py`](elitepp/pipeline.py) |

## Results on LT-ParkingLot (sessions 01 → 02)

**Registration.** Session 02 (coral) aligned onto the session-01 map (blue) without any initial transform.

<p align="center"><img src="assets/result_registration.png" width="100%" alt="Session 02 aligned onto the session 01 map"></p>

**Lifelong map update.** A parking area before (left) and after (right) integrating session 02:
cars parked in session 01 that are gone in session 02 are removed from the map.

<p align="center"><img src="assets/result_dor.png" width="100%" alt="Parking area before and after the lifelong update"></p>

## Install

```bash
conda create -n elitepp python=3.12 -y
conda activate elitepp
pip install -e ".[viz,dev]"     # viz: rerun-sdk + viser, dev: pytest
```

A CUDA GPU is used for classification when available (CPU works, slower).

## Data

Each session can be an RPGO output directory directly, or use the original ELite layout:

```
<dataset_dir>/<session>/
├── optimized_poses.txt # preferred: RPGO KITTI poses, one 3x4 pose per scan
├── poses.txt           # optional fallback for the original ELite layout
└── Scans/
    ├── 000000.pcd     # scan in the sensor frame
    └── ...
```

The loader prefers `optimized_poses.txt` when both pose files exist, otherwise uses
`poses.txt`, and logs the selected file. No renaming or symlinks are needed. Scan
`Scans/000000.pcd` corresponds to pose row 0, and scans must be in the sensor frame.
Other RPGO files (descriptors, timestamps and `posegraph.g2o`) are not required.
Input sessions are read only; results go to `output_dir`.

Set `dataset_dir` to the parent directory containing your sessions and list their
directory names in `sessions`. Paths are relative to the current working directory;
absolute paths are also supported. The ParkingLot example uses
`../dataset/parkinglot/{01..06}`.

## Unified ROS 2 update entry point

ELitePP is also available through `session_align update.launch.py`. Set `method: elitepp`, provide an ordered `sessions` list (A, B, C) and a new `output_dir`; no prior session alignment is required. Algorithm groups go under `algorithm_parameters.registration` and `algorithm_parameters.dor`. The adapter exports a standard Session, removed-point layer and static observations for BA, and opens the common desktop viewer. See [update methods](../SessionAlign/README.md#选择地图更新方法) and [task template](../SessionAlign/config/update_elitepp.yaml). Install this package in the same Python environment used by ROS launch.

## Run

```bash
elitepp-run configs/parkinglot.yaml            # all sessions in the config, in order
elitepp-run configs/parkinglot.yaml --rrd      # also write a Rerun recording per session
elitepp-run configs/parkinglot.yaml --force    # re-run sessions that already have outputs
```

The first session builds the base map; each next one is aligned to the previous lifelong map.

### RPGO / LiLOC_School（直接读取 Session，无需软链接）

With the ELitePP environment activated, run the supplied config from the package directory:

```bash
cd /home/ros/ros_ws/LIO-SLAM-ROS2/src/Lifelong/ELitePP
elitepp-run configs/liloc_school.yaml
elitepp-view configs/liloc_school.yaml
```

[`configs/liloc_school.yaml`](configs/liloc_school.yaml) reads the existing
`maps/LiLOC_School/se3_kiss/sessions/session-A`, `session-B`, `session-C` directories
in that order. Each directory supplies `Scans/` and `optimized_poses.txt` directly.
The final map is `maps/LiLOC_School/elitepp/output/session-C/lifelong_map.pcd`
(paths here are relative to the workspace root).

| Config key | Meaning |
|---|---|
| `dataset_dir` | Parent directory of the input RPGO Sessions |
| `sessions` | Session directory names, in processing order; the first establishes the map frame |
| `output_dir` | Separate directory for generated maps, aligned poses and voxel statistics |
| `seed` | NumPy random seed |
| `registration` | Window registration parameters; `{}` uses defaults |
| `dor.stats` | Voxel statistics parameters; `{}` uses defaults |
| `dor.classify` | Static/dynamic classification parameters; `{}` uses defaults |

See [parameter reference](docs/parameters.md) for algorithm thresholds. Add `--rrd`
to record debugging data; `--force` recomputes existing outputs. The pipeline performs
registration and map maintenance; it does not read or optimize the RPGO pose graph.

### Outputs

`<output_dir>/config.yaml` holds the fully resolved parameters. Per session `<output_dir>/<session>/`:

| File | Content |
|---|---|
| `aligned_poses.txt` | KITTI poses in the lifelong map frame |
| `session_map.pcd` | static points of this session |
| `session_vrm.npz` | voxel statistics of this session (`keys, hits, exps, grounds, voxel_size`) |
| `lifelong_map.pcd` | lifelong static map after this session |
| `lifelong_removed.pcd` | points rejected by this integration (not the union of all previous removals) |
| `lifelong_vrm.npz` | merged voxel statistics after this session |
| `debug.rrd` | Rerun recording (with `--rrd`) |

## Visualize

**Interactive viewer and DOR tuner (Viser)** — open the printed URL in a browser:

```bash
elitepp-view configs/parkinglot.yaml                      # last session, lifelong map
elitepp-view configs/parkinglot.yaml --session 02 --mode session
```

- points colored by the DOR stage that removed them, by stability ratio, or static only
- trajectories of all sessions
- every classification parameter as a slider / checkbox; changes re-classify the full map on
  the GPU in about 0.5 s
- save tuned parameters as YAML (`tuned_classify_<mode>.yaml`, paste into the config) and
  export the tuned static map

**Debug recordings (Rerun)** — what happened during a run, step by step:

```bash
rerun outputs/parkinglot/02/debug.rrd
```

| Entity | Shows |
|---|---|
| `registration/window` (timeline `window`) | each window under its candidate transform, green = trusted, red = rejected |
| `registration/log` | fitness per window |
| `trajectory/odometry`, `trajectory/aligned` | poses before / after registration |
| `map/previous` | the map the session was aligned to |
| `session/static`, `session/removed/<stage>` | session DOR result split by removal stage |
| `lifelong/...` | the same after integration |
| `*/voxel_ratio` | voxel stability, red (unstable) → amber → blue (stable) |

## Evaluate alignment

ELite protocol (nearest neighbors, 0.5 m inlier threshold): accuracy (AC), RMSE and Chamfer
distance (CD) between two session maps rebuilt from raw scans and any pose file:

```bash
elitepp-eval --src ../dataset/parkinglot/02 outputs/parkinglot/02/aligned_poses.txt \
             --tgt ../dataset/parkinglot/01 ../dataset/parkinglot/01/poses.txt
```

## Repository layout

Development guide and checks: [CONTRIBUTING.md](CONTRIBUTING.md).

```
elitepp/
├── pipeline.py         elitepp-run: session loop, file layout
├── registration.py     window-based registration
├── dor/                dynamic object removal
│   ├── params.py         StatsParams, ClassifyParams
│   ├── stats.py          hit / exposure / ground accumulation
│   └── classify.py       staged static / dynamic decision
├── voxel_map.py        Voxel Ratio Map (sorted int64 voxel codes)
├── evaluate.py         elitepp-eval
├── session.py          scan / pose / pcd I/O
└── viz/
    ├── viewer.py         elitepp-view (Viser)
    ├── rerun_logger.py   --rrd recordings
    └── style.py          shared colors
configs/                YAML configs
tests/                  pytest suite (synthetic data, < 10 s)
docs/                   parameters, implementation notes
assets/                 figures used in this README
```

## Citation

If you use ELite++, please cite:

```bibtex
@INPROCEEDINGS{lee-2026-iccas,
    author={Geonhui Lee and Hyeonjae Gil and Ayoung Kim and Minwoo Jung},
    title={ELite++: Efficient Lifelong LiDAR Mapping via Window-Based Registration and Voxel Ratio Maps},
    booktitle={Proceedings of the International Conference on Control, Automation and Systems (ICCAS)},
    year={2026},
}
```

ELite++ builds on ELite:

```bibtex
@INPROCEEDINGS{hjgil-2025-icra,
    author={Hyeonjae Gil and Dongjae Lee and Giseop Kim and Ayoung Kim},
    title={Ephemerality meets LiDAR-based Lifelong Mapping},
    booktitle={Proceedings of the IEEE International Conference on Robotics and Automation (ICRA)},
    year={2025},
}
```

## License

[MIT](LICENSE)

### Desktop retained/removed overlay

From the workspace root:

```bash
python3 tools/view_elitepp_map.py /path/to/output/session-C/lifelong_map.pcd
```

The Iridescence viewer shows the saved retained map in green and this integration's removed points in red, with independent visibility controls. New runs save `lifelong_removed.pcd` directly. Older outputs replay classification from the saved config, aligned poses, source scans and voxel statistics; the red layer is labeled `RECONSTRUCTED` and is not an original deletion record. Replay differences are reported. Default display includes all points. See [viewer instructions](../../../tools/README.md#elitepp-保留点与删除点对比).
