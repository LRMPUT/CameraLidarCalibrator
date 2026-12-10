---
venue: RAL
year: 2020
repo: LRMPUT__CameraLidarCalibrator
url: https://github.com/LRMPUT/CameraLidarCalibrator
commit: 315d472
paper: Spatiotemporal Calibration of Camera and 3D Laser Scanner
languages: C++ (bundled g2o C/C++)
ros: ROS 1 Melodic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/check_real.py
base_image: ros:melodic-perception-bionic
gpu_required: "no"
data: downloaded authors' stereo_velo.zip (494 MB; 1.05 GB rosbag + stored detections), baked into the image
demo: headless VLP-16 + left camera spatiotemporal calibration on the authors' rosbag (stored chessboard detections and LiDAR markings), then one simulation run with known ground truth
run_command: docker build --progress=plain -t osrr/lrmput__cameralidarcalibrator:demo . && docker run --rm --cpus=3 --name osrr_clc -e ROS_DOMAIN_ID=284 osrr/lrmput__cameralidarcalibrator:demo
result: success
result_detail: "real data: time offset 3.55 ms (paper 3.99 ms), camera 16.7 cm from the VLP-16 (half the 31 cm stereo baseline), 429172/429176 inlier edges; re-detecting the chessboard in 1901 images gives the same result; simulation (50 ms shift, sigma 1 cm): errors 0.06 cm, 0.06 deg, 0.10 ms"
fixes: no Dockerfile upstream (added one for ROS Melodic); g2o built with -j3 instead of buildThirdparty.sh; data from prepareExemplaryData.sh baked in and symlinked into the package; demo script runs the nodes with rosrun and private params instead of roslaunch, ROS master on port 11584; package log dir redirected to /tmp/clc_demo
image_size: 3.46 GB
build_minutes: 17
work_minutes: 30
date: "2026-12-06"
---

## Summary

CameraLidarCalibrator (M. Nowicki, RA-L 2020) estimates the LiDAR-to-camera transform and the
camera-LiDAR time offset from a moving chessboard. It uses B-spline interpolation of the chessboard
plane over time, one timestamp per LiDAR point, and point-to-plane optimisation in g2o. The repo has no
Docker files. I added a ROS Melodic image that builds the bundled g2o and the catkin package, and that
contains the authors' example data.

The default `docker run` does two things, without a display:

1. It runs the README's real-data example (`run_rosbag_velo.launch`: Velodyne VLP-16 and the left camera
   of the stereo rig). It uses the stored camera chessboard detections and the stored manual LiDAR
   markings.
2. It runs one simulation with known ground truth.

The demo ends with `[demo] RESULT: PASS`.

How the real-data run compares with the paper (Sec. V-A):
- **Time offset:** 3.55 ms. The paper gives Δt1 = 3.99 ms for the left camera, so the difference is
  0.44 ms.
- **Position:** the left camera sits 16.7 cm along the LiDAR's y axis. That is consistent with the
  31 cm stereo baseline: roughly half of it, as for a camera on one side of the VLP-16.

The paper's spatial accuracy check (0.74 cm / 0.97° between left and right calibrations, compared with
kalibr) cannot be reproduced. The download contains only the left-camera detections
(`stereo_left.txt`), and there is no kalibr stereo extrinsic.

Optional run with `DEMO_REDETECT=1`: the OpenCV chessboard detection is redone on all 1901 bag images.
It finds 953 chessboards and gives the same calibration (3.55213 ms, same transform to 1e-6).

The simulation ran with a 50 ms artificial time shift and σ = 1 cm LiDAR noise. Errors were 0.062 cm,
0.056° and 0.10 ms. That is consistent with the paper's Fig. 4, where errors are sub-cm and
sub-millisecond at small σ.

## Repository

- `src/CameraLaserCalibration.cpp`: the main pipeline. It covers camera detections, the LiDAR range
  image with per-point relative time, contour reading or manual marking (OpenCV window), point
  selection, plane fit and the call to the optimiser.
- `src/Optimization.cpp`: the g2o problem (SE3 + time vertex, point-to-plane edges with B-spline
  interpolation).
- `examples/rosbag`, `examples/simulation`: the two executables.
- `launch/run_rosbag_velo.launch`, `launch/run_sim.launch`: launch files for the two executables. The
  README calls the second one `run_sin.launch`.
- `EXTERNAL/g2o`: the bundled g2o. `CMakeLists.txt` links its `.so` files by absolute path from
  `EXTERNAL/g2o/lib`.
- The README says the refactor is unfinished. Automatic LiDAR chessboard detection (`LaserDetection`)
  is experimental and commented out. The supported LiDAR paths are manual marking of 4 corners in a GUI,
  or reading stored markings.

## Steps

1. Read the README, CMakeLists, launch files and sources.
   - With `read_chessboards_from_file=true` and `read_countours_from_file=true`, the rosbag example needs
     no GUI. `CameraDetection::showDetections` is a `const false`.
   - Only the manual-marking path (`read_countours_from_file=false`) opens an `imshow`/`waitKey(0)`
     window, so it cannot run headless.
2. Downloaded the data to check its contents. `stereo_velo.zip` is 494 MB at about 1.5 MB/s. It contains
   `stereo_velo.bag` (1.05 GB), `stereo_left.txt` and `laser_detection.txt`. There is no right-camera
   file.
3. Downloaded the arXiv version of the paper (2006.16081) for the reference values. VLP-16 setup:
   Δt1 = 3.99 ms (left), Δt2 = 3.77 ms (right), 31 cm baseline, 0.74 cm / 0.97° left-right
   consistency.
4. Wrote the `Dockerfile`:
   - Base `ros:melodic-perception-bionic`, plus `libsuitesparse-dev`, freeglut, GL, QGLViewer and
     `python-catkin-tools`.
   - The data download is its own layer.
   - g2o is built with the `buildThirdparty.sh` cmake flags but `make -j3`.
   - The package is built with `catkin build -j1 --make-args -j3`.
   - The first build succeeded with no code fixes: g2o took 6.1 min and the catkin build 2.5 min, about
     17 min in total including the in-image data download, at host load average ~12–14.
5. First run printed `placeholder`. BuildKit had sent the build context before I replaced a placeholder
   `run_demo.sh`. I rebuilt (cached up to the last layers) and removed the stale image by ID.
6. `docker/run_demo.sh`:
   - Starts `roscore -p 11584` (11300 + ROS_DOMAIN_ID).
   - Symlinks the package `log/` directory to `/tmp/clc_demo/pkg_log`.
   - Runs `camera_lidar_calibrator_node` with the launch-file parameters given as private `_param:=`
     arguments, then `camera_lidar_calibrator_sim`. The simulation writes under
     `log/<package path>/sim` relative to the working directory, so the script creates that directory
     first.
   - `docker/check_real.py` parses `result_left.txt`.
7. Full demo run, 14:50:40–14:51:07 (27 s), `--cpus=3`, host load average 11.7–10.8. Real-data part:
   15 s, about 1 core. Simulation: 9 s. Result: PASS.
8. Optional run with `DEMO_REDETECT=1`: 150 s for the re-detection pass (load average about 10 → 8).
   It gave an identical calibration.

## Result

```
[demo] === real data: left ===
Image buf size : 1901
Image cloud size : 340
readChessboardDetections.size() 954
Number of lidar points: 429175
Number of different chessboards: 953
Starting optimization with initialGoodEdges = 191033
--- Calibration result ---
Optimized time shift : 0.00355208
Optimized laser in camera :
 -0.0108131   -0.999937 -0.00310232    0.167186
 0.00764841   0.0030197   -0.999966  -0.0734293
   0.999912  -0.0108365  0.00761528  -0.0294195
[demo] left: exit code 0, 15 s, contours used: 340
[demo] real left: time offset 3.552 ms (paper 3.99 ms), |t| = 0.1850 m, rot angle 120.01 deg, rmse/good/total = 0.00559999/429172/429176 -> OK
[demo]   laser-in-camera t = [0.1672 -0.0734 -0.0294] m; camera-in-laser t = [0.0318 0.1671 -0.0727] m
[demo] === simulation ===
Real TlaserInCam
 0.0612317  -0.995943   0.065942   0.105617
 0.0891252 -0.0603465  -0.994191   -0.14155
  0.994136  0.0667531  0.0850685   0.680375
Total points: 146101
--- Calibration result ---
Optimized time shift : -0.0501029
Optimized laser in camera :
 0.0610567  -0.995923   0.066404   0.106015
 0.0899933 -0.0607644  -0.994087   -0.14159
  0.994069  0.0666716  0.0859164    0.68085
[demo] sim: exit code 0, 9 s (artificial time shift 0.05 s, sigma 0.01 m)
[demo] sim errors: metric 0.062 cm, rotation 0.056 deg, time -0.103 ms -> OK
[demo] RESULT: PASS
```

With `DEMO_REDETECT=1` (1901 images processed, 953 chessboards detected):
`Optimized time shift : 0.00355213` and the same transform.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/LRMPUT__CameraLidarCalibrator.git
cd LRMPUT__CameraLidarCalibrator
docker build --progress=plain -t osrr/lrmput__cameralidarcalibrator:demo .
docker run --rm --cpus=3 --name osrr_clc -e ROS_DOMAIN_ID=284 osrr/lrmput__cameralidarcalibrator:demo
# only one part:         ... osrr/lrmput__cameralidarcalibrator:demo /docker/run_demo.sh real|sim
# redo camera detection: ... -e DEMO_REDETECT=1 ... /docker/run_demo.sh real
# keep logs:             ... -v $PWD/out:/tmp/clc_demo ...
```

## Limitations / notes

- **Spatial accuracy against the paper:** this could not be checked. The download includes only the
  left-camera chessboard file, and the rosbag topic for the right camera is not used by the launch file.
  Without right-camera intrinsics and a kalibr stereo extrinsic, the paper's 0.74 cm / 0.97° check
  cannot be repeated.
- **Time offset:** the 0.44 ms gap from the paper's 3.99 ms may come from different settings or
  markings in the paper run. The README notes the code was refactored after publication.
- **Manual LiDAR marking** (`read_countours_from_file=false`) needs an X display and mouse clicks
  (OpenCV window). It was not exercised.
- **Automatic LiDAR detection** is unfinished upstream and commented out in `calibrate()`. Not
  exercised.
- **Upstream path bug:** the projection image dump writes `path + "log/img…"` without a `/`, so the
  images land in a sibling directory of the package (`camera_lidar_calibratorlog…`). It is harmless in
  the container.
- **SICK MRS6124 experiment:** its data is not provided.
- CPU only; no GPU needed. Image size 3.46 GB, including the 1.05 GB rosbag.
