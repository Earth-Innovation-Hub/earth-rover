# rover-compute: the earth-rover's onboard SLAM/semantics stack.
# x86 + CUDA build stands in for the Jetson AGX Orin (JetPack 6.2 ships CUDA 12.6).
FROM nvidia/cuda:12.6.3-runtime-ubuntu24.04

ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8 ROS_DISTRO=jazzy
RUN apt-get update && apt-get install -y --no-install-recommends \
      curl ca-certificates gnupg lsb-release git build-essential cmake pkg-config \
      libeigen3-dev libopencv-dev libboost-serialization-dev libssl-dev \
      libgl1-mesa-dev libglew-dev libepoxy-dev python3-numpy python3-opencv python3-yaml \
 && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
 && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" > /etc/apt/sources.list.d/ros2.list \
 && apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-base ros-jazzy-cv-bridge ros-jazzy-image-transport ros-jazzy-sensor-msgs \
      ros-jazzy-nav-msgs ros-jazzy-tf2-ros ros-jazzy-rosbag2-storage-mcap ros-jazzy-rmw-fastrtps-cpp \
      python3-colcon-common-extensions \
 && rm -rf /var/lib/apt/lists/*

ARG JOBS=4
WORKDIR /opt/src
RUN git clone --depth 1 -b v0.9.1 https://github.com/stevenlovegrove/Pangolin.git \
 && cmake -S Pangolin -B Pangolin/build -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF \
      -DBUILD_PANGOLIN_PYTHON=OFF -DBUILD_TESTS=OFF \
 && cmake --build Pangolin/build -j${JOBS} && cmake --install Pangolin/build && ldconfig && rm -rf Pangolin/build

# Same ORB-SLAM3 fork as on the rover. Viewer forced off in every example so it runs headless.
RUN git clone --depth 1 https://github.com/zang09/ORB-SLAM3-STEREO-FIXED.git /opt/ORB_SLAM3 \
 && cd /opt/ORB_SLAM3 \
 && sed -i 's/-std=c++11/-std=c++17/g; s/-std=c++14/-std=c++17/g; s/COMPILEDWITHC11/COMPILEDWITHC11 -DCOMPILEDWITHC17/' CMakeLists.txt Thirdparty/*/CMakeLists.txt \
 && sed -i 's/CHECK_CXX_COMPILER_FLAG("-std=c++0x" COMPILER_SUPPORTS_CXX0X)//' CMakeLists.txt \
 && sed -i 's/mnFullBAIdx++;/mnFullBAIdx = true;/' src/LoopClosing.cc \
 && for f in Examples/*/*.cc; do sed -i -E 's/(System::[A-Z_]+), *true\)/\1, false)/' "$f"; done \
 && cd Thirdparty/DBoW2 && cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j${JOBS} \
 && cd ../g2o && cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j${JOBS} \
 && cd ../Sophus && cmake -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF && cmake --build build -j${JOBS} \
 && cd /opt/ORB_SLAM3/Vocabulary && tar xzf ORBvoc.txt.tar.gz \
 && cd /opt/ORB_SLAM3 && cmake -B build -DCMAKE_BUILD_TYPE=Release \
 && cmake --build build -j${JOBS} --target ORB_SLAM3 mono_euroc mono_inertial_euroc stereo_euroc stereo_inertial_euroc \
 && rm -rf build/CMakeFiles

ENV LD_LIBRARY_PATH=/opt/ORB_SLAM3/lib:/opt/ORB_SLAM3/Thirdparty/DBoW2/lib:/opt/ORB_SLAM3/Thirdparty/g2o/lib:/usr/local/lib
COPY entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["sleep", "infinity"]