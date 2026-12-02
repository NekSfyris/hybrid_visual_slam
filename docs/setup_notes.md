# Setup notes

These are my notes from setting the system up in 2019, tidied up. Versions are what worked for me on Ubuntu 16.04 with ROS Kinetic.

## Dependencies

- **ROS Kinetic**, following the [official instructions](http://wiki.ros.org/kinetic/Installation/Ubuntu).
- **OpenCV 3.3.1** (the version that comes with ROS Kinetic).
- **Eigen 3.2.10.** Eigen 3.3.3 gave build errors, so I built 3.2.10 from source and ran `sudo make install`.
- **Pangolin**, built from [source](https://github.com/stevenlovegrove/Pangolin) with `cmake .. && cmake --build .`. It needs `libglew-dev`, the OpenGL dev packages, and optionally `ffmpeg` and `libjpeg/libpng/libtiff` dev packages.
- **suitesparse and boost:** `sudo apt-get install libsuitesparse-dev libboost-all-dev`
- **libzip**, so DSO can read zipped datasets:
  ```bash
  sudo apt-get install zlib1g-dev
  cd hybrid_visual_slam/LCSD_SLAM/DSO/thirdparty && tar -zxvf libzip-1.1.1.tar.gz
  cd libzip-1.1.1 && ./configure && make && sudo make install
  sudo cp lib/zipconf.h /usr/local/include/zipconf.h
  ```

## Building LCSD-SLAM

Run `LCSD_SLAM/build.sh`. It builds ORB-SLAM2, its ROS node, DSO and the DSO ROS package, and adds the ORB-SLAM2 ROS package to `ROS_PACKAGE_PATH` in `~/.bashrc`. Open a new terminal afterwards so `rosrun` can find it.

DSO_ROS prints CMake warnings about policy CMP0003 and the linker search path. They are harmless.

## NAO and ROS

Install the NAO driver into a catkin workspace:

```bash
cd ~/catkin_ws/src
git clone https://github.com/ros-naoqi/naoqi_bridge.git
rosdep install -i -y --from-paths ./naoqi_bridge
cd .. && catkin_make
```

Connect over Wi-Fi or a cable (`ifconfig` shows your interface name):

```bash
roslaunch naoqi_driver naoqi_driver.launch nao_ip:=<NAO_IP> roscore:=127.0.0.1 network_interface:=<interface>
rqt_image_view   # check the camera stream
```

### Camera resolution

LCSD-SLAM expects 640×480. To stream at that resolution, edit `naoqi_driver/share/boot_config.json` (it needs write permission):

```json
"front_camera": { "enabled": true, "resolution": 2, "fps": 60, "recorder_fps": 30 }
```

### Exposure

NAO's exposure value runs from 0 to 510, and the exposure time in ms is the value divided by 10. Settings that worked well under lab lighting were brightness 104, contrast 58 and saturation 137. Auto exposure then settled around exposure 333 (33.3 ms) and gain 230.

## Geometric calibration

I used the ROS [camera_calibration](http://wiki.ros.org/camera_calibration/Tutorials/MonocularCalibration) package with the 8×6 checkerboard printed on A4 (24.6 mm squares):

```bash
rosrun camera_calibration cameracalibrator.py --size 8x6 --square 0.0246 \
    image:=/naoqi_driver/camera/front/image_raw camera:=/naoqi_driver/camera/front --no-service-check
```

DSO's `camera.txt` wants the intrinsics relative to the image size: fx/width, fy/height, cx/width, cy/height.

## Photometric calibration

1. **Response curve.** Open the Choregraphe project in `choregraphe/exposure_sweep`, connect to NAO and run it. Then start `dataset_maker` with `fixed_exposure:=-1` and touch NAO's head so both start together. The behaviour sweeps the exposure while `dataset_maker` records images and logs each exposure to `times.txt`.
2. **Vignette.** Record about 600 images of a plain, evenly lit wall with the [AR marker](https://github.com/tum-vision/mono_dataset_code) in view, from different angles, with `fixed_exposure:=333`. In this dataset's `camera.txt`, use `crop` as the rectification mode.
3. Build [mono_dataset_code](https://github.com/tum-vision/mono_dataset_code). For ArUco 1.3.0, add `#include <opencv2/imgproc/imgproc.hpp>` to `aruco_test_board_gl.cpp` and `aruco_test_board_gl_mask.cpp`. Then run:
   ```bash
   ./responseCalib /path/to/nao_response/
   ./vignetteCalib /path/to/nao_vignette/
   ```
   The images must sit directly inside the zip, not in a subfolder.

## Useful while debugging

- `rosrun tf view_frames && evince frames.pdf` draws the TF tree.
- `rosrun rqt_graph rqt_graph` shows which nodes talk to each other.
- `rosrun rviz rviz -d <naoqi_driver>/share/nao.rviz` shows the robot model.
- [chrony](https://answers.ros.org/question/296657/ros-time-synchronization-in-isolated-local-network/) keeps NAO's and the laptop's clocks in sync.
