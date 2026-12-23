# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

CBGL (Filotheou, IROS 2024, "CBGL: Fast Monte Carlo Passive Global Localisation of 2D LIDAR Sensor") localises a 2D lidar in a known occupancy grid from one scan, with no initial guess and no motion. It disperses pose hypotheses uniformly over free space (`dl` positions per m², `da` orientations each), ranks them by the Cumulative Absolute Error per Ray (CAER) between the measured scan and a map-scan cast from each hypothesis, keeps the best `top_k_caers`, refines each by scan-to-map-scan matching and publishes the best refined pose.

This branch (`lyrical-devel`) is a ROS 2 Lyrical rewrite (package `cbgl_global_localisation`, C++23). The ROS 1 Kinetic package used for the paper is on branch `kinetic-devel`. The scan matcher (FSM / "x1"), ray casting and grid types come from the separate package `fsm_localisation` (https://github.com/fourier-scan-matcher/fsm-localisation), which must be in the same workspace.

## Build

```sh
mkdir -p ws/src && cd ws/src
git clone https://github.com/li9i/cbgl.git
git clone https://github.com/fourier-scan-matcher/fsm-localisation.git
cd .. && rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to cbgl_global_localisation
colcon test --packages-select fsm_localisation cbgl_global_localisation
```

`fsm_localisation` compiles with `-Ofast -ffast-math` by default (`FSM_LOCALISATION_EXACT_FP=OFF`); cbgl copies whatever options it records (`FSM_LOCALISATION_BUILT_COMPILE_OPTIONS`).

## Run

```sh
ros2 launch cbgl_global_localisation cbgl.launch.xml        # stand-by
ros2 service call /cbgl/global_localisation std_srvs/srv/Trigger
```

Inputs: `/scan` (LaserScan, centred on the heading, e.g. `angle_min = -pi` for 360 rays), `/map` (latched OccupancyGrid) or `map_file` (map_server YAML + PGM). A TF `base_frame_id` -> scan frame must exist. Output: `/initialpose` (robot pose, stamped as the scan). All settings in `cbgl/config/params.yaml`.

## Architecture

- `cbgl/src/cbgl/cbgl.cpp`, `include/cbgl/cbgl.hpp`: ROS-free core (dispersal, CAER sift, refinement via `fsm_localisation`, selection).
- `free_space.cpp`: free-cell extraction and hypothesis draw; `map_file.cpp`: YAML/PGM reader.
- `cbgl_interface.cpp`, `cbgl_interface_node.cpp`: ROS 2 node (parameters, subscriptions, Trigger service, TF, publishing).
- `cbgl/test/`: gtests on the pillar-room fixtures and launch tests of the node.

## Docker

- `docker/Dockerfile` (upstream): context is the parent directory holding `cbgl/` and `fsm-localisation/` side by side; `docker compose build` in `docker/`.
- `docker/Dockerfile.demo` (replication): standalone, clones `fsm-localisation` at a pinned commit, builds with `MAKEFLAGS=-j3`, downloads the Willow Garage map of ROS `navigation_stage`.
  - `docker build --progress=plain -f docker/Dockerfile.demo -t osrr/li9i__cbgl:demo .`
  - `docker run --rm --cpus=3 -e ROS_DOMAIN_ID=58 osrr/li9i__cbgl:demo` runs `docker/demo/willow_demo.py`: random free poses, 360-ray scans cast in Python with rmax 10 m and N(0, 0.05²) noise, `dl = 3e4 / free area` (paper Sec. V-B), one service call per pose, prints `[demo] RESULT: PASS|FAIL` (pass: ≥ 90 % of answers within 0.5 m).
  - `... osrr/li9i__cbgl:demo /opt/cbgl_demo/run_paper_poses.sh` runs `docker/demo/paper_poses_demo.py`: the 16 poses of the paper's Sec. V-B on the author's maps (zip downloaded at build time with a sha256 check, unpacked in `/opt/cbgl_demo/paper_data`), 100 attempts per pose, compared with the CBGL bars of Fig. 8b. It prints `[paper] RESULT: PASS|FAIL` (pass: inlier share within ±5 points of the figure in each environment). About 70 minutes on 3 CPUs; `ATTEMPTS` shortens it.
  - `... -e OUTPUT_DIR=/out -v <out>:/out osrr/li9i__cbgl:demo /opt/cbgl_demo/run_csal.sh` runs the paper's experiment with real scans (Sec. V-A, Table I). `csal_data.py` downloads the author's bag (218 MB, doi:10.5281/zenodo.25522842, CC BY 4.0), checks its md5, reads it with `rosbags` (no ROS 1) and pairs the 6669 true poses with scans; `csal_demo.py` localises every scan (`EVERY=n` for every n-th); `csal_eval.py` compares with Table I and prints `[csal] RESULT: PASS|FAIL`. The true poses are poses of `base_footprint`; the sensor is 0.21 m ahead and upside down.
  - `... osrr/li9i__cbgl:demo /opt/cbgl_demo/run_tests.sh` runs both packages' `colcon test`.
- `docker/Dockerfile.kinetic` (replication): the ROS 1 code at `fb9dab1` (PLICP refinement, closest to the paper) for the same experiment. `csal_ros1.py` runs three single-threaded nodes side by side, each with its own ROS master; `csal_eval.py` in the ROS 2 image evaluates its `answers_ros1.csv`. The header of the file has the commands.
