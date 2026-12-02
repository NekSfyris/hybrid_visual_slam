# Hybrid visual SLAM on the NAO humanoid robot

Real-time monocular SLAM on the NAO robot, running over ROS. This work builds on [LCSD-SLAM](https://github.com/sunghoon031/LCSD_SLAM) by Lee and Civera, which ran on recorded datasets, and this work extends it to run on a real robot.

![NAO mapping an outdoor amphitheater live. ORB-SLAM2 camera view and map on top, DSO map and trajectory below](results/nao_live_slam_amphitheater.gif)


## System overview

![System overview](results/system_overview.png)

- **DSO** (direct) undistorts each incoming frame geometrically and photometrically, tracks the camera and initialises the whole system. When a keyframe is marginalized, its pose and points are sent to ORB-SLAM2.
- **ORB-SLAM2** (feature-based) uses the DSO pose as the starting guess for a motion-only bundle adjustment, then runs local mapping, loop closing, relocalization and global bundle adjustment.
- Both run in parallel on a laptop. NAO streams its top camera over a wired or Wi-Fi ROS connection and is driven with a [keyboard teleoperation node](https://github.com/NekSfyris/Nao-Keyboard-Teleoperation) while it maps.

This was was built and tested for ROS Kinetic and Ubuntu 16.04. 

## Results

Further results with the system running live. More scenarios and the failure cases are in chapter 5 of the [thesis](docs/thesis_nektarios_sfyris.pdf).

**Loop closure in an outdoor amphitheater.** Drift made part of the map overwrite itself, then a loop was detected and a global bundle adjustment pulled the two ends of the trajectory back together.

![Outdoor amphitheater with loop closure](results/amphitheater_loop_closure.jpg)

**Outdoor route.**

![NAO mapping an outdoor route live](results/nao_live_slam_outdoor.gif)

**Indoor loop.**

![Indoor loop around the ECE department](results/corridor_loop.jpg)

**Climbing a stairway.**

![Stairway reconstruction](results/stairway.jpg)

**Mapping the Kouretes lab robots.**

![Lab robots reconstruction](results/lab_robots.jpg)


## Building

Tested on Ubuntu 16.04 with ROS Kinetic, OpenCV 3.3.1 and Eigen 3.2.10 (Eigen 3.3 did not build).

1. Install Pangolin, suitesparse and libzip, as described in [docs/setup_notes.md](docs/setup_notes.md).
2. Clone and build.
   ```bash
   git clone https://github.com/NekSfyris/hybrid_visual_slam.git
   ./hybrid_visual_slam/LCSD_SLAM/build.sh
   ```
3. For the robot side, install [naoqi_driver](http://ros-naoqi.github.io/naoqi_driver/install.html), then build the packages in `catkin_ws` with `catkin_make`.


## Running live on NAO

```bash
# 1. Connect to the robot over Wi-Fi or a cable
roslaunch naoqi_driver naoqi_driver.launch nao_ip:=<NAO_IP> network_interface:=<your_interface>

# 2. Start ORB-SLAM2
cd hybrid_visual_slam/LCSD_SLAM/ORB_SLAM2
rosrun ORB_SLAM2 Mono Vocabulary/ORBvoc.txt ../../calibration/nao/Nao_Robot_full_SLAM.yaml

# 3. Start DSO on the live camera
cd ../DSO_ROS/catkin_ws && source devel/setup.bash
roslaunch dso_ros DSO_Live.launch calib_dir:=$HOME/hybrid_visual_slam/calibration/nao
```

Then walk the robot around, for example with [Nao-Keyboard-Teleoperation](https://github.com/NekSfyris/Nao-Keyboard-Teleoperation). To try the system without a robot, use one of the TUM monoVO launch files in `LCSD_SLAM/DSO_ROS/catkin_ws/src/dso_ros/launch`.


## Calibration

The files in `calibration/nao/` describe the NAO top camera at 640x480.

- `camera.txt` holds the intrinsics in DSO format and matches `Nao_Robot_full_SLAM.yaml` (fx 555.85, fy 557.92, cx 311.15, cy 235.43).
- `vignette.png` is the smoothed vignette from the thesis, stored at 8 bits instead of the original 16.
- `pcalib.txt` was digitised from the final response curve in the thesis, so it is approximate.

The original calibration output was lost, so the last two were recovered from the thesis figures. They work as a starting point. For another robot, or for best accuracy, update the intrinsics in both `camera.txt` and `Nao_Robot_full_SLAM.yaml`, then record new datasets with `dataset_maker` and rerun `mono_dataset_code`.

```bash
# Response curve. Run the Choregraphe exposure sweep at the same time, then touch NAO's head to start
roslaunch dataset_maker dataset_maker.launch out_dir:=$HOME/nao_response/ fixed_exposure:=-1 file_format:=1
# Vignette. Lock the exposure and keep the AR marker in view
roslaunch dataset_maker dataset_maker.launch out_dir:=$HOME/nao_vignette/ fixed_exposure:=333 file_format:=0
```

## License

The code is released under GPLv3, like the LCSD project it builds on.
