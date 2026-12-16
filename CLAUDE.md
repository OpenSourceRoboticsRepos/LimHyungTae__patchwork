# CLAUDE.md

## What this is

Patchwork (Lim, Oh, Myung, "Patchwork: Concentric Zone-Based Region-Wise Ground Segmentation With Ground
Likelihood Estimation Using a 3D LiDAR Sensor", RA-L 2021): ground segmentation of 3D LiDAR scans. The scan is
split into a Concentric Zone Model (CZM: 4 zones of ring x sector bins), each bin gets a region-wise ground plane
fit (R-GPF), and Ground Likelihood Estimation (GLE: uprightness, elevation, flatness) accepts or rejects each bin's
plane. ATAT (All-Terrain Automatic heighT estimator) optionally auto-calibrates the sensor height. Header-only C++
(PCL, Eigen, TBB for per-bin parallelism) with a ROS 2 (Jazzy) node. The current master is the ROS 2 port; the
ROS 1 Noetic version is the `v0.2` release, and the exact paper version lives in url-kaist/Ground-Segmentation-Benchmark.

## Layout

- `include/patchwork/patchwork.hpp` - the algorithm (`PatchWork<PointT>`: parameters declared on the rclcpp node,
  `estimate_ground(cloud, ground, nonground)`, `get_time()`); `zone_models.hpp`, `sensor_configs.hpp`,
  `types.hpp` (`PointXYZILID`), `utils.hpp` (SemanticKITTI ground classes, `calculate_precision_recall`,
  `discern_ground`).
- `include/tools/kitti_loader.hpp` (velodyne/*.bin + labels/*.label), `pcd_loader.hpp`, `tictoc.hpp`;
  `include/label_generator/` (nanoflann, `.label` writer).
- `src/main.cpp` - the only target built (`run_patchwork`). Online mode: subscribes `/patchwork/input_cloud`
  (remapped by the launch file), publishes `ground`, `non_ground`, `cloud_groundseg_lidar`, `lidar_out` in
  namespace `patchwork`. With `evaluate_semantickitti:=true` it loops over `dataset_path`, logs
  `[n] Precision | Recall` and appends `n,time,precision,recall,precision_naive,recall_naive` to
  `$HOME/patchwork/<basename(dataset_path)>.txt`.
- `src/offline_own_data.cpp`, `ros_kitti_publisher.cpp`, `pub_for_legoloam.cpp`, `launch/ros1/`, `msg/` - ROS 1
  leftovers, not built.
- `launch/run_patchwork.launch.yaml` (`scan_topic`, `sensor_type` = config file name, `verbose`, `start_rviz`),
  `launch/evaluate.launch.yaml` (velodyne64 config); `config/{velodyne16,velodyne64,ouster64,ouster128}.yaml`;
  `rviz/`; `materials/000000-000002.pcd` (Ouster OS1-128 scans, 240000 points, binary_compressed).

## Build / run (upstream)

```bash
colcon build --packages-up-to patchwork --cmake-args -DCMAKE_BUILD_TYPE=Release
ros2 launch patchwork evaluate.launch.yaml evaluate_semantickitti:=true dataset_path:=/path/sequences/04
ros2 launch patchwork run_patchwork.launch.yaml scan_topic:=/points sensor_type:=velodyne16
```

## Docker (replication)

- `Dockerfile` (`ros:jazzy-ros-base`): apt PCL/TBB/ROS deps (plus `pcl-tools`, `ros-jazzy-launch-yaml`), `colcon
  build --packages-select patchwork` in `/ros2_ws` (3 parallel jobs), non-root user `demo`. CPU only.
- `docker/run_demo.sh` (default CMD): part 1 converts the bundled PCDs to ASCII (`pcl_convert_pcd_ascii_binary`),
  starts `run_patchwork.launch.yaml sensor_type:=ouster128` and streams them with `docker/scan_player.py`, which
  logs ground / non-ground counts per scan. Part 2 (only if `DATASET_PATH`, default `/data/seq`, has
  `velodyne/` + `labels/`): runs `evaluate.launch.yaml` (with `HOME` set to the output dir) and
  `docker/summarize_eval.py`, which prints mean precision / recall / F1 / Hz. Ends with `[demo] RESULT: PASS|FAIL`
  (part 2 passes at mean precision and recall >= 85 %, env `MIN_PRECISION` / `MIN_RECALL`). Env `MAX_FRAMES`,
  `SEQ`, `OUT_DIR`.
- `docker/fastdds.xml` (`FASTRTPS_DEFAULT_PROFILES_FILE`): 16 MB SHM segment so 3.8 MB scans are not fragmented
  over UDP. `docker/entrypoint.sh` sources ROS and the workspace.

```bash
docker build -t osrr/limhyungtae__patchwork:demo .
docker run --rm osrr/limhyungtae__patchwork:demo                                    # bundled scans only
docker run --rm -v <kitti>/dataset/sequences/04:/data/seq:ro -e SEQ=04 osrr/limhyungtae__patchwork:demo
```
For parallel ROS 2 runs on one host add a unique `-e ROS_DOMAIN_ID=<N>`. SemanticKITTI data: KITTI odometry
velodyne scans + `http://www.semantic-kitti.org/assets/data_odometry_labels.zip`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/limhyungtae__patchwork:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/limhyungtae__patchwork:demo osrr/limhyungtae__patchwork:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
