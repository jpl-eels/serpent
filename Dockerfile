# SERPENT (jpl-eels/serpent) - ROS Noetic lidar/inertial SLAM with principled ICP covariance estimation
# (Talbot et al., "Principled ICP Covariance Modelling in Perceptually Degraded Environments for the
# EELS Mission Concept", IROS 2023).
#
# The image builds GTSAM 4.2.0 from source (serpent requires exactly 4.2.0), fast_gicp, and the whole
# catkin package suite (eigen_ext, eigen_gtsam, eigen_ros, statistics_msgs, pointcloud_tools, serpent,
# imu_tools, navigation_tools, camera_tools) plus the gtest unit tests and a small headless demo package
# (docker/serpent_covariance_demo).
#
# Build (at most 3 parallel jobs; override with --build-arg JOBS=N):
#     docker build -t serpent:demo .
#
# Run the demo (unit tests of the covariance models + synthetic corridor/room ICP covariance demo),
# prints "[demo] RESULT: PASS|FAIL":
#     docker run --rm serpent:demo
#
# Other entry points:
#     docker run --rm serpent:demo /catkin_ws/devel/lib/serpent/test_serpent          # serpent gtests
#     docker run --rm serpent:demo rosrun serpent_covariance_demo covariance_demo     # demo only
#     docker run --rm -it serpent:demo bash                                          # roslaunch serpent serpent.launch ...
#
# There is no public dataset or launch configuration for the EELS robot (see README "Roadmap"), so the full
# SLAM pipeline can only be run with your own rosbag and configuration files.

FROM ros:noetic-perception-focal

ARG JOBS=3
ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j${JOBS}

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates \
        libboost-all-dev libtbb-dev libeigen3-dev libpcl-dev libopencv-dev \
        python3-catkin-tools \
        ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-cv-bridge ros-noetic-image-transport \
        ros-noetic-tf2-ros ros-noetic-tf2-eigen ros-noetic-message-filters ros-noetic-std-srvs \
        ros-noetic-nav-msgs ros-noetic-rosunit \
    && rm -rf /var/lib/apt/lists/*

# GTSAM 4.2.0 (serpent: find_package(GTSAM 4.2.0 EXACT)); use the system Eigen so it matches PCL/ROS.
RUN git clone --depth 1 --branch 4.2.0 https://github.com/borglab/gtsam.git /opt/gtsam-src \
    && cmake -S /opt/gtsam-src -B /opt/gtsam-src/build \
        -DCMAKE_BUILD_TYPE=Release \
        -DGTSAM_USE_SYSTEM_EIGEN=ON \
        -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
        -DGTSAM_BUILD_TESTS=OFF \
        -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
        -DGTSAM_BUILD_UNSTABLE=OFF \
        -DGTSAM_WITH_TBB=OFF \
        -DGTSAM_BUILD_PYTHON=OFF \
    && cmake --build /opt/gtsam-src/build -j"${JOBS}" \
    && cmake --install /opt/gtsam-src/build \
    && ldconfig \
    && rm -rf /opt/gtsam-src

# fast_gicp (pinned commit) in the catkin workspace
RUN mkdir -p /catkin_ws/src \
    && git clone https://github.com/SMRT-AIST/fast_gicp.git /catkin_ws/src/fast_gicp \
    && git -C /catkin_ws/src/fast_gicp checkout 0e7ec1441c99f7be453db2ea216d5de029387417

COPY . /catkin_ws/src/serpent

WORKDIR /catkin_ws
RUN source /opt/ros/noetic/setup.bash \
    && catkin init \
    && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_VGICP_CUDA=OFF \
    && catkin build --no-status -j"${JOBS}" -p 1 \
        fast_gicp eigen_ext eigen_gtsam eigen_ros statistics_msgs pointcloud_tools serpent \
        imu_tools navigation_tools camera_tools serpent_covariance_demo \
    && git -C /catkin_ws/src/serpent apply docker/patches/test_serpent_ros_conversion.patch \
    && catkin build --no-status -j"${JOBS}" -p 1 --no-deps --catkin-make-args tests -- \
        eigen_ext eigen_ros pointcloud_tools serpent

RUN useradd -m -s /bin/bash serpent && chown -R serpent:serpent /catkin_ws
USER serpent
ENV HOME=/home/serpent

ENTRYPOINT ["/catkin_ws/src/serpent/docker/entrypoint.sh"]
CMD ["/catkin_ws/src/serpent/docker/run_demo.sh"]
