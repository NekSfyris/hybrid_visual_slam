# Hybrid visual SLAM on the NAO humanoid

Real-time monocular SLAM on a NAO robot, running live over ROS. A direct method (DSO) tracks the camera frame by frame, and a feature-based method (ORB-SLAM2) closes loops and keeps the map consistent.

This repository contains the code and thesis of the Diploma thesis *Hybrid Visual Simultaneous Localization and Mapping (SLAM) on the Nao Robot using ROS* (Technical University of Crete, July 2019), supervised by Assoc. Prof. Michail G. Lagoudakis. It builds on [LCSD-SLAM](https://github.com/sunghoon031/LCSD_SLAM) by Lee and Civera, which ran on recorded datasets, and extends it to run on a real robot.

![NAO mapping an outdoor amphitheater live. ORB-SLAM2 camera view and map on top, DSO map and trajectory below](results/nao_live_slam_amphitheater.gif)

## System overview

![System overview](results/system_overview.png)

- **DSO** (direct) undistorts each incoming frame geometrically and photometrically, tracks the camera and initialises the whole system. When a keyframe is marginalized, its pose and points are sent to ORB-SLAM2.
- **ORB-SLAM2** (feature based) uses the DSO pose as the starting guess for a motion-only bundle adjustment, then runs local mapping, loop closing, relocalization and global bundle adjustment.
- Both run in parallel on a laptop. NAO streams its top camera over a wired or Wi-Fi ROS connection and is driven with a [keyboard teleoperation node](https://github.com/NekSfyris/Nao-Keyboard-Teleoperation) while it maps.

## Main components

**Live camera input.** The original LCSD-SLAM reads image folders from public datasets. A new `dso_live` ROS node tracks a live image topic instead, with its own frame reader and a live version of the DSO to ORB-SLAM2 bridge. All changes to the original code are listed in [LCSD_SLAM/MODIFICATIONS.md](LCSD_SLAM/MODIFICATIONS.md).

**Camera calibration for NAO.** DSO needs the camera response curve, the vignetting and the exposure time of every frame, none of which are documented for NAO. The intrinsics were calibrated with a checkerboard, and a photometric calibration pipeline was built around three parts.
- `dataset_maker`, a ROS package that records NAO images together with a `times.txt` of timestamps and exposure times
- a Choregraphe behaviour that sweeps the camera exposure while recording
- TUM's [mono_dataset_code](https://github.com/tum-vision/mono_dataset_code), which estimates the response curve and the vignette from those recordings

**Camera pose from the robot's own motion** (experimental). `nao_mover` combines NAO's odometry with the head and neck joint transforms to estimate the top camera pose, as a first step towards recovering the scale of monocular SLAM. It is not integrated with the SLAM system.

![Photometric calibration. Estimated inverse response curve on the left, vignette on the right](results/photometric_calibration.png)

## Results

All results come from NAO walking with the system running live. More scenarios and the failure cases are in chapter 5 of the [thesis](docs/thesis_nektarios_sfyris.pdf).

**Loop closure in an outdoor amphitheater.** Drift made part of the map overwrite itself, then a loop was detected and a global bundle adjustment pulled the two ends of the trajectory back together.

![Outdoor amphitheater with loop closure](results/amphitheater_loop_closure.jpg)

**Outdoor route.** From a covered parking area out onto a garden path, with large changes in light along the way.

![NAO mapping an outdoor route live](results/nao_live_slam_outdoor.gif)

**Indoor loop.** Three 90 degree turns around a building floor, with strong brightness changes along the way.

![Indoor loop around the ECE department](results/corridor_loop.jpg)

**Climbing a stairway.** Keyframes have to be created quickly to capture the change in height.

![Stairway reconstruction](results/stairway.jpg)

**Mapping the Kouretes lab robots.** Observing the same scene from many viewpoints gives a denser map than expected from a sparse method.

![Lab robots reconstruction](results/lab_robots.jpg)

**Limitations seen in testing.** Strong reflections, as in a classroom, can break the coupled map even when tracking holds, and a poor initialisation can leave the map at the wrong scale, which is the usual weakness of a single camera.

## Repository layout

```
hybrid_visual_slam/
├── LCSD_SLAM/                    # LCSD-SLAM (DSO + ORB-SLAM2) with the live camera node
├── catkin_ws/src/
│   ├── dataset_maker/            # records NAO images and times.txt for photometric calibration
│   └── nao_mover/                # experimental camera pose from odometry and joints
├── calibration/nao/              # camera.txt, pcalib.txt, vignette.png and ORB-SLAM2 settings
├── choregraphe/exposure_sweep/   # NAO behaviour that sweeps the camera exposure
├── launch/                       # robot_pose_ekf set up for NAO odometry and IMU
├── docs/                         # thesis and setup notes
└── results/                      # figures and GIFs used in this README
```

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

Then walk the robot around, for example with [Nao-Keyboard-Teleoperation](https://github.com/NekSfyris/Nao-Keyboard-Teleoperation). The visualisation runs more smoothly with only the ORB-SLAM2 viewer open. To try the system without a robot, use one of the TUM monoVO launch files in `LCSD_SLAM/DSO_ROS/catkin_ws/src/dso_ros/launch`.

## Calibration files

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

## Known limitations

- The live node assumes the same exposure time for every frame. NAO's auto exposure changes it, so lock the exposure during runs for best tracking.
- The map scale is arbitrary, as with any single camera SLAM. `nao_mover` is a starting point for recovering it from odometry, not a finished solution.
- Built for ROS Kinetic and Ubuntu 16.04, both end of life.

## Credits and license

Built on [LCSD-SLAM](https://github.com/sunghoon031/LCSD_SLAM) (S. H. Lee, J. Civera), [ORB-SLAM2](https://github.com/raulmur/ORB_SLAM2) (R. Mur-Artal, J. D. Tardós), [DSO](https://github.com/JakobEngel/dso) and [mono_dataset_code](https://github.com/tum-vision/mono_dataset_code) (J. Engel et al., TU Munich), and [naoqi_driver](https://github.com/ros-naoqi/naoqi_driver). Their original licenses are kept in their folders.

The code is released under GPLv3, like the projects it builds on. The thesis PDF in `docs/` is © Nektarios Sfyris and is not covered by the GPL.
