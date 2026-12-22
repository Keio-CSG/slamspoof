# SLAMSpoof (Nagata et al., "SLAMSpoof: Practical LiDAR Spoofing Attacks on Localization Systems Guided by
# Scan Matching Vulnerability Analysis", ICRA 2025): offline robustness evaluation of LiDAR SLAM on recorded data.
# ROS 1 Noetic / Ubuntu 20.04, CPU only, headless.
#
# Build:  docker build -t slamspoof:demo .
# Data:   docker/fetch_data.sh <data>      (the authors' example bag 10_11.bag, 1.1 GB, linked from README.md)
# Demo:   docker run --rm -v <data>:/data:ro slamspoof:demo
#         KISS-ICP on the bag, frame-wise SMVS, one simulated placement per SMVS bin of Table I, two modes; ends with
#         "[demo] RESULT: PASS|FAIL". All 16 placements and A-LOAM (hours): add -e PLACEMENTS= -e ALGOS="kiss aloam".
#         Keep the results with -v <out>:/out -e OUT=/out. Other settings: header of docker/run_demo.sh.
FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive

# snapshots.ros.org answers 403: use packages.ros.org with the current ROS signing key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        git libceres-dev python3-pip python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# Versions of the paper's era: rosbags 0.9.23 is the last for Python 3.8 (scripts/spoofing_editer_imu.py imports
# rosbags.typesys.types and rosbags.serde.cdr_to_ros1, which the current release 0.11.11 no longer has); kiss-icp
# 0.4.0 is used with the parameters of the authors' earlier run_slam.launch.
RUN python3 -m pip install --no-cache-dir "pip<25" \
    && python3 -m pip install --no-cache-dir numpy==1.24.4 pandas==2.0.3 matplotlib==3.7.5 \
        rosbags==0.9.23 small-gicp==1.0.0 kiss-icp==0.4.0 evo==1.30.0

# A-LOAM, pinned; OpenCV 4 constant and header and C++14 for the PCL of Ubuntu 20.04.
RUN git clone https://github.com/HKUST-Aerial-Robotics/A-LOAM /catkin_ws/src/A-LOAM \
    && cd /catkin_ws/src/A-LOAM && git checkout -q e51f88c12b483ce42dfa219783712c7234dc8c08 \
    && sed -i 's/CV_LOAD_IMAGE_GRAYSCALE/cv::IMREAD_GRAYSCALE/g' src/kittiHelper.cpp \
    && sed -i 's#<opencv/cv.h>#<opencv2/opencv.hpp>#' src/scanRegistration.cpp \
    && sed -i 's/-std=c++11/-std=c++14/' CMakeLists.txt \
    && . /opt/ros/noetic/setup.sh \
    && cd /catkin_ws && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

COPY . /opt/slamspoof
RUN chmod +x /opt/slamspoof/docker/*.sh /opt/slamspoof/docker/*.py

RUN useradd -m -u 1000 demo
ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1 MPLBACKEND=Agg OMP_NUM_THREADS=3
USER demo
CMD ["/opt/slamspoof/docker/run_demo.sh"]
