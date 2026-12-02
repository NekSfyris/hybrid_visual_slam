# Modifications

This folder is a copy of [LCSD-SLAM](https://github.com/sunghoon031/LCSD_SLAM) by S. H. Lee and J. Civera (commit 29398f5, March 2020), released under GPLv3. It was modified by Nektarios Sfyris in 2019 and tidied up in 2026 so the system can run on a live ROS camera stream.

The original MATLAB results in `results_and_matlab/` were left out to keep the repository small. They are available in the original repository.

## New files

- `DSO_ROS/catkin_ws/src/dso_ros/src/dso_node_live.cpp`, the `dso_live` node that tracks a live image topic
- `DSO_ROS/catkin_ws/src/dso_ros/src/ros_output_wrapper_live.cpp`, the bridge from DSO to ORB-SLAM2 for the live node
- `DSO_ROS/catkin_ws/src/dso_ros/launch/DSO_Live.launch`
- `MODIFICATIONS.md`, this file

## Changed files

- `DSO/src/util/DatasetReader.h`, new `FolderReader` class that loads the calibration for live frames
- `DSO_ROS/catkin_ws/src/dso_ros/include/dso_ros/dso_node.h`, members needed by the live node
- `DSO_ROS/catkin_ws/src/dso_ros/src/main.cpp`, updated to the current `addActiveFrame` signature (this file is not built by default)
- `DSO_ROS/catkin_ws/src/dso_ros/CMakeLists.txt` and `package.xml`, build the `dso_live` node and its dependencies
- `build.sh`, runs from any folder instead of a fixed path
