/*
 * NAO dataset recorder for photometric calibration
 */

#ifndef DATASET_MAKER_H
#define DATASET_MAKER_H

#include <ros/ros.h>
#include "sensor_msgs/Image.h"

#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <cstdlib>// For mkdir

#include <boost/filesystem.hpp>

#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>
#include "std_msgs/String.h"

#include <naoqi_bridge_msgs/HeadTouch.h>

#include "boost/lexical_cast.hpp" 
#include <bits/stdc++.h> 

#define IMAGE_MAX_SIZE 5// Image names run from 00000 to 99999

using namespace cv;
using namespace std;

using boost::lexical_cast; 

static const std::string OPENCV_WINDOW = "Image window";
int global_count;

class ImageConverter
{

public:

  ImageConverter();
  virtual ~ImageConverter();
  void imageCb(const sensor_msgs::ImageConstPtr& img);

  void headButton(const naoqi_bridge_msgs::HeadTouch& headtouch_msg);

  void initializer();
  void finish();
  void timesFillFunc(string id, std_msgs::Header& header, double exposure_time);

  ros::NodeHandle nh;
  ros::Subscriber image_sub_;
  ros::Subscriber head_sub_;
  ros::Publisher headPub;

  std_msgs::Header header;

  cv::Mat img_conv;

  bool initFrame;// Set once the first frame has been received
  int headerStartFrame_ID;// Sequence number of the first frame from the robot
  int frame_ID;
  double timestamp_double;
  double exposure; // Exposure time in ms is this value divided by 10

  std::string folder_name;
  std::string folder_path;
  std::string times_path;
  std::string image_path;

  int out_dir;
  int img_dir;

  const char *file_path;
  fstream myfile;

private:

  std::string dataset_file_path;
  int file_format;

  int max_images;
  int color_code;

  double max_exposure;// Highest exposure value NAO allows
  double min_exposure;
  double fixed_exposure;// Exposure value written to times.txt for every frame, or a negative value to log the swept exposure

  bool touched;// Recording starts once NAO's head is touched

};

#endif