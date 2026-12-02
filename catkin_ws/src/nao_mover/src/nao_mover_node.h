/*
 * Experimental NAO top camera pose node
 */

#ifndef NAO_MOVER_H
#define NAO_MOVER_H

#include <stdio.h>
#include <stdlib.h>
#include <iostream>
#include <thread>

#include "ros/ros.h"

#include "std_msgs/String.h"
#include "sensor_msgs/Range.h"
#include "sensor_msgs/JointState.h"

#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Pose.h>
#include <nav_msgs/Odometry.h>

#include <naoqi_bridge_msgs/JointAnglesWithSpeed.h>
#include <naoqi_bridge_msgs/JointTrajectoryAction.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_msgs/TFMessage.h>
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"

#define RAD2DEG 57.2957795 // One radian in degrees

using namespace std;

const double PI = 3.14159265358979323846;
const double speed=10;
const double angle=30;

const int cnt=40;

class MoveNao
{

public:

  MoveNao();
  void TFManagement(const tf2_msgs::TFMessage::ConstPtr& msg);
  void OdomManagement(const nav_msgs::Odometry::ConstPtr& msg);

  void Navigation(const float &mover_loop_rate);
  bool InitializeTF(const tf2_msgs::TFMessage::ConstPtr& msg);
  bool InitializeOdom(const nav_msgs::Odometry::ConstPtr& msg);

  ros::NodeHandle nh;
  ros::Publisher twist_pub;
  ros::Publisher head_pub;

  ros::Subscriber tf_sub;
  ros::Subscriber odom_sub;

  float setting_loop_rate = 10.0;

  tf2::Quaternion q1, q2;// Initial rotations of the Neck and Head frames
  tf2::Quaternion q3;// Initial odometry rotation

  double sCtx, sCty, sCtz;// Initial camera translation relative to Head
  double sBtx, sBty, sBtz;// Initial odometry translation

  bool initFrame, initOdom;// Set once the frames and odometry have been initialised

private:

  // Base movement
  double linear_x;
  double linear_y;
  double angular_val;

  double linear_scale;
  double angular_scale;

  // Head movement
  double head_pitch;
  double head_yaw;

  double head_pitch_scale;
  double head_yaw_scale;

  // Combined odometry rotation and translation
  geometry_msgs::Point odom_point;
  
  tf2::Quaternion odom_q;

  // Movement messages
  naoqi_bridge_msgs::JointAnglesWithSpeed headAngles;

  geometry_msgs::Twist twist;

};

#endif