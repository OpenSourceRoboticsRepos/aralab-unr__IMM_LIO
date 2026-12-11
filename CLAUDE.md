# CLAUDE.md

## What this is
IMM-LIO (aralab-unr, University of Nevada Reno; IROS 2024 paper "A Multi-model Fusion of LiDAR-inertial Odometry
via Localization and Mapping", Nguyen et al.). A FAST-LIO2-derived LiDAR-inertial odometry (ROS 1 Noetic, C++14)
that runs three iterated error-state Kalman filters (motion models; README: constant velocity, constant
acceleration, constant turn rate) in parallel and fuses them with an Interacting Multiple Model (IMM) scheme:
model probabilities `mu` are updated from the LiDAR-measurement likelihood of each filter.
Map: ikd-Tree (incremental kd-tree), point-to-plane residuals, as in FAST-LIO2.

## Build (native)
ROS Noetic, PCL, Eigen, python3-dev (Python.h is included). In a catkin workspace:
`catkin_make` -- but upstream `include/common_lib.h` includes `<fast_lio/Pose6D.h>`, which only exists if
FAST-LIO is in the same workspace; the Docker build adds `docker/shim/fast_lio/Pose6D.h` via
`CPLUS_INCLUDE_PATH` and builds `imm_lio_generate_messages_cpp` first (no target dependency declared).
Create `<pkg>/Log/` before running (the node fopen()s `Log/pos_log.txt` etc. without checks).

## Run
`roslaunch imm_lio velodyne.launch` (+ rviz) and `rosbag play <bag>`; inputs `sensor_msgs/PointCloud2`
(Velodyne with per-point `time` and `ring`) and `sensor_msgs/Imu`. Topics/extrinsics in `config/velodyne.yaml`
(or `ouster64.yaml`). Output: `/Odometry`, `/cloud_registered`, `/path`. The IMM transition matrix `p_ij` is
hard-coded in `src/IMM_lio.cpp`.

## Architecture
- `src/IMM_lio.cpp` -- node: buffers, `sync_packages`, per scan: `Process_imm/ca/ct` (IMU propagation +
  undistortion for each model), ikd-Tree map, `update_imm/ca/ct` (iterated updates), IMM mixing of pos/rot/vel/
  biases and covariance, publish.
- `src/IMU_Processing.hpp` -- IMU init and per-model forward propagation / backward undistortion.
- `include/IKFoM_toolkit/immform/imm_form.hpp` -- the three ESIKF variants (FAST-LIO's esekfom extended).
- `src/preprocess.cpp` -- LiDAR front ends (Livox/Velodyne/Ouster), `include/ikd-Tree/`.
- `include/use-ikfom.hpp` -- 23-dim state, process model.

## Docker (replication)
- `Dockerfile` (ros:noetic-perception-focal): builds the package in `/ws`, installs evo; `docker/demo/` ->
  `/opt/demo`.
- Data: the authors' UNR bags (Google Drive) are no longer public, UrbanNav-HK bags are 35 GB. The demo uses the
  first 254 s of NCLT 2012-02-02 (public; `docker/fetch_nclt.sh` + `docker/demo/nclt_to_bag.py`, ~1.75 GB bag)
  with `docker/demo/nclt.yaml` (HDL-32E -> MS25 extrinsic).
- `docker/demo/run_demo.sh` (default CMD): `run_one.sh` (roscore, headless `imm_nclt.launch`, bag at 1x,
  /Odometry recorder) then `analyze.py` (poses, jumps, latency, IMM mu stats, ATE vs. GT, `[demo] RESULT:`).
- See the Dockerfile header for the build/run commands.
