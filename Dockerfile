# CameraLidarCalibrator (Nowicki, RA-L 2020) -- headless replication image (CPU only).
#
# ROS 1 Melodic / Ubuntu 18.04; builds the bundled g2o (EXTERNAL/g2o, with -j3 instead of
# buildThirdparty.sh) and the catkin package, and bakes in the authors' exemplary data
# (stereo_velo.zip, ~494 MB, from prepareExemplaryData.sh).
#
# Build:
#   docker build --progress=plain -t osrr/lrmput__cameralidarcalibrator:demo .
# Run the demo (real-data VLP-16 + left stereo camera calibration from the stored
# chessboard / LiDAR markings, then a simulation run with known ground truth):
#   docker run --rm --cpus=3 --name osrr_clc -e ROS_DOMAIN_ID=284 \
#       osrr/lrmput__cameralidarcalibrator:demo
# Only one of the two parts:  ... osrr/lrmput__cameralidarcalibrator:demo /docker/run_demo.sh real|sim
# Interactive shell:          ... -it osrr/lrmput__cameralidarcalibrator:demo bash
# Logs (result0.txt, chessboards.txt, ...) are written to /tmp/clc_demo (mount it to keep them).
# The ROS master listens on port 11300+ROS_DOMAIN_ID (11584 for 284).

FROM ros:melodic-perception-bionic

ARG JOBS=3
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git wget curl unzip ca-certificates \
        libeigen3-dev libsuitesparse-dev freeglut3-dev libglu1-mesa-dev libgl1-mesa-dev \
        libqglviewer-dev-qt5 qtbase5-dev \
        python-catkin-tools \
    && rm -rf /var/lib/apt/lists/*

# Authors' exemplary data (prepareExemplaryData.sh); separate layer so code changes do not re-download.
RUN mkdir -p /opt/exemplaryData && cd /opt/exemplaryData \
    && curl -fsSL -o stereo_velo.zip https://chmura.put.poznan.pl/s/uiarLNg1KmKf1Nx/download \
    && unzip -q stereo_velo.zip && rm stereo_velo.zip && ls -la /opt/exemplaryData/*

WORKDIR /catkin_ws/src/camera_lidar_calibrator
COPY CMakeLists.txt package.xml LICENSE README.md ./
COPY EXTERNAL EXTERNAL

# buildThirdparty.sh equivalent with a bounded number of jobs.
RUN cd EXTERNAL/g2o && rm -rf build && mkdir build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_WITH_MARCH_NATIVE=OFF \
    && make -j${JOBS} \
    && ls ../lib

COPY include include
COPY src src
COPY examples examples
COPY launch launch
RUN . /opt/ros/melodic/setup.sh && cd /catkin_ws \
    && catkin config --extend /opt/ros/melodic --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build --no-status -j1 -p1 --make-args -j${JOBS} \
    && ln -s /opt/exemplaryData /catkin_ws/src/camera_lidar_calibrator/exemplaryData \
    && mkdir -p /catkin_ws/src/camera_lidar_calibrator/log

ENV LD_LIBRARY_PATH=/catkin_ws/src/camera_lidar_calibrator/EXTERNAL/g2o/lib:/catkin_ws/src/camera_lidar_calibrator/lib
COPY docker /docker
RUN chmod +x /docker/*.sh
CMD ["/docker/run_demo.sh", "all"]
