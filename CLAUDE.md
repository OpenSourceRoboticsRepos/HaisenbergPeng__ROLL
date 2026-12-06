# CLAUDE.md

## What this is

ROLL (IROS 2022, Peng et al.): long-term robust LiDAR-based localization in a prior map with
**temporary mapping** (TMM). A LOAM-style scan-to-map global matching module localizes against a
saved keyframe map; when the inlier ratio drops (scene changes, unmapped areas) it switches to a
temporary sliding-window map, which is merged back into the global map once matching is reliable
again. A GTSAM pose-graph fuses the LIO odometry (the authors' FAST_LIO fork) with the noisy global
matching results, with a consistency check on the odometry drift. Evaluated on NCLT.

ROS 1 catkin package `roll` (C++14). Upstream targets Ubuntu 16.04 / Kinetic, PCL 1.7, GTSAM 4.0.2.

## Build (native)

```
mkdir -p catkin_ws/src && cd catkin_ws/src
git clone https://github.com/HaisenbergPeng/ROLL.git
git clone https://github.com/HaisenbergPeng/FAST_LIO.git   # needs livox_ros_driver msgs
cd .. && catkin_make
```
Deps: pcl_ros, cv_bridge (OpenCV 3: `opencv/cv.h` is included), Ceres, GTSAM 4.0.x.

## Run

1. Download NCLT session(s); convert to rosbag with `scripts/nclt_data2bag_BIN.py` (Python 2,
   `record_time`/`root_dir` hard-coded at the top). Bag topics: `velodyne_points` (with per-point
   `time`, `ring`), `imu_6`, `imu_euler`, `/ground_truth`, `/fix`.
2. Mapping with GT poses: `roslaunch roll GTmapping_nclt.launch` + `rosbag play <bag> --clock`.
   Keyframe map (poses.txt + corner/surfN.pcd) is written on shutdown (Ctrl-C) to
   `saveKeyframeMapDirectory` if `saveKeyframeMap: true`.
3. Localization: `roslaunch roll loc_nclt.launch` + another session's bag. Initial pose from
   `/ground_truth` (else `initialGuess`). On shutdown writes `path_mapping.txt`, `path_fusion.txt`,
   ... (utime x y z r p y) to `saveMapDirectory` when `savePose: true`.
4. Evaluation: `matlab/errorDist*.m` (ATE vs NCLT GT, converting GT body pose to IMU position).

All paths in `config/*.yaml` are the authors' absolute paths (`/mnt/sdb/...`); override them.

Gotchas: `mapOptimizationGT` writes keyframe `poses.txt` with a leading timestamp column (9 cols)
but the localization loader in `mapOptmization.cpp` reads 8 columns -> strip column 1 first.
Maps/poses are only written on node shutdown; a roslaunch Ctrl-C escalates to SIGTERM after
15 s and can truncate the save, so `rosnode kill` the map node and wait for it to exit.
`initialGuess` in `params_nclt_loc.yaml` is for 2012-03-17 (used when no GT arrives in time).

## Architecture

- `src/scanRegistration.cpp` - LOAM edge/plane feature extraction on the deskewed
  `cloud_registered_body` from FAST_LIO -> `/roll/feature/cloud_info` (`msg/cloud_info.msg`).
- `src/mapOptmization.cpp` (sic) - main node: keyframe map loading, global scan-to-map matching
  (`include/LOAMmapping.h`), temporary mapping mode, map merging/update, loop closure, saving.
- `src/globalOpt.cpp` / `include/globalOpt.h` - GTSAM fusion of LIO (`/Odometry`) and global poses.
- `src/mapOptimizationGT.cpp` - map building with NCLT ground-truth poses.
- `config/params_nclt_{loc,mappingGT}.yaml`, `launch/{loc_nclt,GTmapping_nclt}.launch`.
- FAST_LIO fork: `fast_lio/launch/mapping_nclt.launch` + `config/velodyne_nclt.yaml`
  (NCLT extrinsics), publishes `/cloud_registered_body` and `/Odometry`.

## Docker (replication)

Files added (untracked): `Dockerfile`, `docker/`.
- `Dockerfile`: `ros:melodic-ros-base-bionic` (snapshots.ros.org), apt PCL 1.8/OpenCV 3.2/Ceres
  1.13, GTSAM 4.0.2 from source, FAST_LIO fork @043ce49, message-only `docker/livox_ros_driver`.
- `docker/fetch_nclt_sample.sh <dir> [sessions]` - GT csv + ms25/ms25_euler/gps_rtk csv + only the
  first `VEL_MB` MB of the velodyne tarball (time-ordered `velodyne_hits.bin` is its first member).
- `docker/make_bag.py` - runs the upstream converter with substituted paths; tolerates the
  truncated .bin and clips GT/IMU/GPS to the lidar time span.
- `docker/launch/{gtmapping,loc}_headless.launch` - upstream launches without RViz, dirs as args.
- `docker/eval_loc.py` - Python port of `matlab/errorDist.m`.
- `docker/run_demo.sh` (default CMD) - convert, GT-map `MAP_SESSION` (2012-02-02), localize
  `LOC_SESSION` (2012-03-17), evaluate, print `[demo] RESULT: PASS|FAIL`.

```
docker build --progress=plain -t osrr/haisenbergpeng__roll:demo .
docker run --rm --name osrr_roll -e ROS_MASTER_URI=http://localhost:11352 \
    -v $PWD/nclt:/data osrr/haisenbergpeng__roll:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/haisenbergpeng__roll:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/haisenbergpeng__roll:demo osrr/haisenbergpeng__roll:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
