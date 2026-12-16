---
venue: IROS
year: 2023
repo: jpl-eels__serpent
url: https://github.com/jpl-eels/serpent
commit: 93d07c0
paper: Principled ICP Covariance Modelling in Perceptually Degraded Environments for the EELS Mission Concept
languages: C++, MATLAB, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/entrypoint.sh, docker/run_demo.sh, docker/patches/test_serpent_ros_conversion.patch, docker/serpent_covariance_demo/ (package.xml, CMakeLists.txt, src/covariance_demo.cpp)
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "synthetic (generated room/corridor point clouds); bundled test/data/imu_up_10msg.bag for the gtests"
demo: "gtest suites (eigen_ext, eigen_ros, pointcloud_tools, serpent incl. the ICP covariance derivative checks vs MATLAB values) + synthetic room/corridor point-to-plane ICP with serpent's Censi/LLS covariance"
run_command: docker build -t osrr/jpl-eels__serpent:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/jpl-eels__serpent:demo
result: partial
result_detail: "all 12 packages build; 138 gtests pass (serpent 27 incl. 4 ICP covariance-model checks); synthetic demo PASS: room Censi sigma 0.73-0.77x Monte-Carlo spread, corridor axis flagged (sigma_x/sigma_yz = 45); no public dataset, so the SLAM pipeline and the paper's EELS results were not run"
fixes: GTSAM 4.2.0 built from source (system Eigen, no march=native); fast_gicp pinned in the workspace; test_serpent did not compile (missing ros_conversion include/source), patched inside the image only; demo package includes serpent/include directly since serpent exports no INCLUDE_DIRS
image_size: 4.19 GB
build_minutes: 14
work_minutes: 75
date: "2026-12-16"
---

## Summary

SERPENT is JPL's factor-graph lidar/inertial(/stereo/barometer) SLAM for the EELS snake-robot concept; the IROS 2023
paper's contribution is the closed-form (Censi-style) ICP registration covariance for point-to-point/point-to-plane,
linearised/nonlinear models (`serpent/include/serpent/front_end/lidar/registration_covariance*.hpp`). The whole
catkin suite builds in a ROS Noetic image with GTSAM 4.2.0 from source, all upstream gtests pass (after a small
test-only build fix), and a headless synthetic demo exercises the paper's covariance estimator in a well-constrained
room and a degenerate corridor. Result is `partial`: no dataset or EELS robot configuration is public (README
roadmap item 1), so the full SLAM pipeline and the paper's experiments could not be run.

## Repository

- Catkin packages: `serpent` (frontend/backend/mapping nodes, covariance models, gtests), `eigen_ext`,
  `eigen_gtsam`, `eigen_ros`, `pointcloud_tools`, `statistics_msgs`, `imu_tools`, `navigation_tools`,
  `camera_tools`, mission launch packages (`simulator_prcp_missions`, `ue4_missions`, `snowboard`; data private).
- MATLAB: `degeneracy_analysis/degeneracy_analysis.m` (Symbolic Toolbox derivation of the Hessians; outputs
  committed as `*.txt`), `plotting/` (evaluation from rosbags).
- Dependencies: ROS Noetic, GTSAM exactly 4.2.0, fast_gicp, PCL 1.10, OpenCV (>= 4.4 for SIFT).

## Steps

1. Read README/CMake. `serpent` needs `find_package(GTSAM 4.2.0 EXACT)`, fast_gicp as a catkin package.
2. Dockerfile on `ros:noetic-perception-focal`: apt deps, GTSAM 4.2.0 from source (`GTSAM_USE_SYSTEM_EIGEN=ON`,
   `GTSAM_BUILD_WITH_MARCH_NATIVE=OFF`, no tests/examples/unstable/TBB; ~4 min with -j3), fast_gicp at
   `0e7ec14`, `catkin build` of all packages, then `--catkin-make-args tests`. All builds limited to 3 jobs
   (`ARG JOBS=3`, `MAKEFLAGS=-j3`, `catkin build -j3 -p 1`); all containers run with `--cpus=3` and
   `-e NVIDIA_VISIBLE_DEVICES=void` (CPU only).
3. Build 1 failed in my demo package: `fatal error: serpent/front_end/lidar/registration_covariance.hpp: No such
   file or directory` - serpent's `catkin_package()` exports no `INCLUDE_DIRS`. The covariance code is header-only
   templates, so the demo CMakeLists adds `<repo>/serpent/include` directly.
4. Build 2: the main build (12 packages) succeeded, but the serpent gtest target failed:
   `test/serpent.cpp:121:14: error: 'to_ros' is not a member of 'serpent'` (test file misses
   `#include "serpent/utils/ros_conversion.hpp"`, and the test target does not compile
   `src/utils/ros_conversion.cpp`). Fixed by `docker/patches/test_serpent_ros_conversion.patch`, applied with
   `git apply` inside the image after the main build (upstream files untouched).
5. Build 3 succeeded (~14 min total). Demo run as non-root user `serpent`.
6. Side check (not part of the image): ran `degeneracy_analysis.m` in `gnuoctave/octave:9.4.0` with the Forge
   `symbolic` package (SymPy 1.12) on a scratch copy. Needed one change (`[R, t; 0 0 0 1]` mixing sym/double
   fails with `octave_base_value::map_value(): wrong type argument 'scalar'`; replaced by `sym([0 0 0 1])`).
   The linearised derivations ran (e.g. `d2H_dx2(0,0)=2*(ny*pz-nz*py)**2`, SymPy syntax), but `simplify` of the
   nonlinear (angle-axis) model had not finished after 22 min and was stopped. The C++ gtests already check the
   implementation against the committed MATLAB values, so this was not pursued.

## Result

```
[demo]   test_eigen_ext: [  PASSED  ] 37 tests.
[demo]   test_eigen_ros: [  PASSED  ] 5 tests.      (+ geometry_msgs 10, imu 6, nav_msgs 4, odometry 5, pose 7,
                                                       sensor_msgs 4, statistics_msgs 5)
[demo]   test_pointcloud_tools: [  PASSED  ] 28 tests.
[demo]   test_serpent: [  PASSED  ] 27 tests.
[       OK ] point_to_point_nonlinear.matrices (0 ms)
[       OK ] point_to_point_linear.matrices (0 ms)
[       OK ] point_to_plane_nonlinear.matrices (0 ms)
[       OK ] point_to_plane_linear.matrices (0 ms)
[demo] room scene (8x6x3 m box), point noise 0.010 m, 30 Monte-Carlo trials
  Monte-Carlo trans sigma            [    0.2308     0.1920     0.1334] mm
  Censi (nonlinear p2pl) trans sigma [    0.1683     0.1477     0.1021] mm
  LLS trans sigma                    [    0.1190     0.1044     0.0722] mm
  Monte-Carlo rot sigma              [    3.0994     3.0103     3.9565] mdeg
  Censi rot sigma                    [    3.4250     2.5745     3.2073] mdeg
  Censi / Monte-Carlo ratio          [    0.7291     0.7690     0.7654]
  converged 30/30; check 1 (Censi consistent with Monte Carlo): ok
  check 3 (room not degenerate, max/min sigma = 1.65 < 5): ok
[demo] corridor scene (40 m long, 3 m wide, no end walls), source window 16 m
  Censi trans sigma                  [    5.2306     0.1157     0.1022] mm
  LLS trans sigma                    [    3.6986     0.0818     0.0723] mm
  translation error                  [  -31.8542     0.8393     0.0958] mm
  most uncertain direction: [1.000 0.000 -0.000]
  check 2 (corridor axis flagged, sigma_x/max(sigma_y,sigma_z) = 45.2 > 10): ok
[demo] RESULT: PASS
[demo] RESULT: PASS (unit tests + covariance demo)
```

Qualitatively consistent with the paper: Censi (with d2F/dzdx) is closer to the true spread than the plain LLS
(Hessian-only) covariance, and the covariance identifies the corridor's degenerate axis.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/jpl-eels__serpent.git
cd jpl-eels__serpent
docker build -t serpent:demo .                 # ~15 min, 3 parallel jobs (--build-arg JOBS=N)
docker run --rm serpent:demo                   # prints [demo] RESULT: PASS|FAIL
docker run --rm -it serpent:demo bash          # roslaunch serpent serpent.launch ... with your own <rosbag> and config
```

## Limitations / notes

- No public dataset, launch configuration or ground truth for EELS (README: "Current working configuration/launch
  files for the EELS robot are in closed-source repositories"), so the SLAM pipeline and the paper's quantitative
  results were not reproduced; only the method's implementation (unit tests) and a synthetic demo.
- The synthetic demo is mine, not from the paper. In the room, Censi underestimates the Monte-Carlo spread by
  ~25% (the estimated normals' noise is not modelled). In the corridor the actual error along the axis (32 mm) is
  larger than the Censi sigma (5 mm): the degenerate direction is flagged correctly, but its magnitude is
  underestimated.
- Image uses OpenCV 4.2 (Ubuntu 20.04), so the SIFT stereo feature type is compiled out (by upstream `#if`).
- CPU only; no GPU needed.
- MATLAB symbolic derivation runs in Octave+SymPy only for the linearised models in reasonable time (see Steps 6).

## Reviewer note (main session, 2026-12-16)
Partial confirmed. All 12 packages build and 138 gtests pass, including serpent's 4 covariance-model checks against MATLAB values. But there is no public dataset, so the SLAM pipeline and the paper's EELS experiments were not run. The covariance demo is our own synthetic check, with a room and a corridor scene; it agrees with the paper only qualitatively. Upstream build issue: test_serpent calls to_ros/from_ros without including ros_conversion.hpp, and the test target does not compile ros_conversion.cpp; the image patches this.
