#!/bin/bash
# Builds ORB-SLAM2, its ROS node, DSO and the DSO ROS package, in that order.
# It can be run from any folder.
set -e

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

printf "\n[1] Building ORB-SLAM2\n\n"

echo "Building DBoW2"
mkdir -p "$ROOT/ORB_SLAM2/Thirdparty/DBoW2/build"
cd "$ROOT/ORB_SLAM2/Thirdparty/DBoW2/build"
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j"$(nproc)"

echo "Building g2o"
mkdir -p "$ROOT/ORB_SLAM2/Thirdparty/g2o/build"
cd "$ROOT/ORB_SLAM2/Thirdparty/g2o/build"
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j"$(nproc)"

echo "Extracting the ORB vocabulary"
cd "$ROOT/ORB_SLAM2/Vocabulary"
[ -f ORBvoc.txt ] || tar -xf ORBvoc.txt.tar.gz

echo "Building ORB-SLAM2"
mkdir -p "$ROOT/ORB_SLAM2/build"
cd "$ROOT/ORB_SLAM2/build"
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j"$(nproc)"

printf "\n[2] Building the ORB-SLAM2 ROS node\n\n"

# rosrun needs to find the ORB-SLAM2 ROS package, now and in new terminals
ROS_LINE="export ROS_PACKAGE_PATH=\${ROS_PACKAGE_PATH}:$ROOT/ORB_SLAM2/Examples/ROS"
grep -q -F "$ROS_LINE" ~/.bashrc || echo "$ROS_LINE" >> ~/.bashrc
export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH}:$ROOT/ORB_SLAM2/Examples/ROS"

mkdir -p "$ROOT/ORB_SLAM2/Examples/ROS/ORB_SLAM2/build"
cd "$ROOT/ORB_SLAM2/Examples/ROS/ORB_SLAM2/build"
cmake .. -DROS_BUILD_TYPE=Release
make -j"$(nproc)"

printf "\n[3] Building DSO\n\n"

mkdir -p "$ROOT/DSO/build"
cd "$ROOT/DSO/build"
cmake ..
make -j"$(nproc)"

printf "\n[4] Building the DSO ROS package\n\n"

cd "$ROOT/DSO_ROS/catkin_ws"
catkin_make -DCMAKE_BUILD_TYPE=Release

printf "\nDone. Open a new terminal, or run 'source ~/.bashrc', before using rosrun.\n"
