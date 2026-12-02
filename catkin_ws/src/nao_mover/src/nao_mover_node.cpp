/*
 * Experimental node that estimates the NAO top camera pose from odometry and the head and neck joints.
 * It was a first step towards recovering the scale of monocular SLAM and is not used by the SLAM system.
 */

#include "nao_mover_node.h"

MoveNao::MoveNao(): linear_x(0), linear_y(0), angular_val(0), head_pitch(0), head_yaw(0), linear_scale(0.3), angular_scale(0.5) ,head_pitch_scale(0.1), head_yaw_scale(0.1)
{

  nh.param("scale_angular", angular_scale, angular_scale);
  nh.param("scale_linear", linear_scale, linear_scale);

  twist_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 1);

  headAngles.joint_names.push_back("HeadYaw");
  headAngles.joint_names.push_back("HeadPitch");
  headAngles.joint_angles.resize(2, 0.0f);
  headAngles.relative = 0;
  headAngles.speed = std::min( head_pitch_scale, head_yaw_scale );

  head_pub = nh.advertise<naoqi_bridge_msgs::JointAnglesWithSpeed>("/joint_angles", 1);

  // Listen to the robot's TF frames
  tf_sub = nh.subscribe("/tf", 1, &MoveNao::TFManagement, this);

  odom_sub = nh.subscribe("/naoqi_driver/odom", 1, &MoveNao::TFManagement, this);

  initFrame=false;
  initOdom=false;

  cout << endl << "**************************************" << endl;

}

void MoveNao::TFManagement(const tf2_msgs::TFMessage::ConstPtr& msg)
{

	// TF gives each frame relative to its parent. CameraTop_frame is fixed relative to Head, so its own
	// transform never changes and the head and neck joints have to be combined instead

	// Frame tree is odom, base_link, torso, Neck, Head, CameraTop_frame

	if(initFrame==false)
	{

		if(InitializeTF(msg))
		{

			initFrame=true;

		}

	}
	else
	{

		// Camera pose is the body pose combined with the camera pose relative to the head
		// Camera rotation combines the body rotation with the head and neck joint rotations
		
		// Camera position relative to the Head frame
	    double Ctx = msg->transforms[46].transform.translation.x;
	    double Cty = msg->transforms[46].transform.translation.y;
	    double Ctz = msg->transforms[46].transform.translation.z;

		// Current Head frame
		tf2::Quaternion qNew1(msg->transforms[0].transform.rotation.x, msg->transforms[0].transform.rotation.y, msg->transforms[0].transform.rotation.z, msg->transforms[0].transform.rotation.w);
	    tf2::Matrix3x3 m1(qNew1);// Rotation matrix from the quaternion
	    double Hroll, Hpitch, Hyaw;
	    m1.getRPY(Hroll, Hpitch, Hyaw);

	    // Current Neck frame
	    tf2::Quaternion qNew2(msg->transforms[1].transform.rotation.x, msg->transforms[1].transform.rotation.y, msg->transforms[1].transform.rotation.z, msg->transforms[1].transform.rotation.w);
	    tf2::Matrix3x3 m2(qNew2);// Rotation matrix from the quaternion
	    double Nroll, Npitch, Nyaw;
	    m2.getRPY(Nroll, Npitch, Nyaw);

	    // Combined roll, pitch and yaw. For now only the latest values are kept
	    double troll, tpitch, tyaw;
	    troll = Hroll;
	    tpitch = Hpitch;
	    tyaw = Nyaw;

	    // Camera translation
	    double tx, ty, tz;
	    tx = Ctx;
	    ty = Cty;
	    tz = Ctz;

	    // Subtract the initial values so the rotation starts from zero
		tf2::Matrix3x3 m11(q1);
	    m11.getRPY(Hroll, Hpitch, Hyaw);
	    tf2::Matrix3x3 m22(q2);
	    m22.getRPY(Nroll, Npitch, Nyaw);

	    troll = troll - Hroll;// Zero, since the head cannot roll
	    tpitch = tpitch - Hpitch;
	    tyaw = tyaw - Nyaw;

	    tx = tx - sCtx;
	    ty = ty - sCty;
	    tz = tz - sCtz;

		cout << "Camera translation x, y, z = " << tx << ", " << ty << ", " << tz << endl;
		cout << "Camera rotation in euler deg x, y, z = " << troll * RAD2DEG  << ", " << tpitch * RAD2DEG << ", " << tyaw * RAD2DEG << endl;

		// The top camera translation and rotation are known at this point. Next they are combined with the odometry

		// Translation in x and y still needs to be verified

		tf2::Matrix3x3 m(odom_q);
	    m.getRPY(Nroll, Npitch, Nyaw);

		// Rotation is the odometry rotation plus the head pitch and the neck yaw, and translation is the odometry
		// translation plus the camera offset from the head. Adding Euler angles like this is only an approximation
		// All angles in radians
		troll = Nroll;
	    tpitch = Npitch + tpitch;
	    tyaw = Nyaw + tyaw;

	    tx = odom_point.x + tx;
	    ty = odom_point.y + ty;
	    tz = odom_point.z;

		cout << "TOTAL translation x, y, z = " << tx << ", " << ty << ", " << tz << endl;
		cout << "TOTAL rotation in euler deg x, y, z = " << troll * RAD2DEG  << ", " << tpitch * RAD2DEG << ", " << tyaw * RAD2DEG << endl;

	}

}

bool MoveNao::InitializeTF(const tf2_msgs::TFMessage::ConstPtr& msg)
{

	// Initial camera translation relative to the Head frame
	sCtx = msg->transforms[46].transform.translation.x;
	sCty = msg->transforms[46].transform.translation.y;
	sCtz = msg->transforms[46].transform.translation.z;

	// Initial camera rotation from the Neck and Head frames, used as the reference for later rotations

	// Head relative to Neck
	double sHrx = msg->transforms[0].transform.rotation.x;// Expected to be zero
	double sHry = msg->transforms[0].transform.rotation.y;// Negative is up, positive is down
	double sHrz = msg->transforms[0].transform.rotation.z;// Expected to be zero
	double sHrw = msg->transforms[0].transform.rotation.w;

	// Neck relative to torso
	double sNrx = msg->transforms[1].transform.rotation.x;// Expected to be zero
	double sNry = msg->transforms[1].transform.rotation.y;// Expected to be zero
	double sNrz = msg->transforms[1].transform.rotation.z;// Negative is right, positive is left
	double sNrw = msg->transforms[1].transform.rotation.w;

	double roll, pitch, yaw;

	// Head
	tf2::Quaternion qInit1(sHrx, sHry, sHrz, sHrw);
    q1 = qInit1;

    // Neck
    tf2::Quaternion qInit2(sNrx, sNry, sNrz, sNrw);
    q2 = qInit2;

    cout << "Initialzed Top Camera Frame values!" << endl;
    return true;

}

void MoveNao::OdomManagement(const nav_msgs::Odometry::ConstPtr& msg)
{

	if(initOdom==false)
	{

		if(InitializeOdom(msg))
		{

			initOdom=true;

		}

	}
	else
	{

		// Body position in the odometry frame
	    double x = msg->pose.pose.position.x;
	    double y = msg->pose.pose.position.y;
	    double z = msg->pose.pose.position.z;

		// Orientation quaternion
	    tf2::Quaternion q(msg->pose.pose.orientation.x, msg->pose.pose.orientation.y, msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
	    // Rotation matrix from the quaternion
	    tf2::Matrix3x3 m(q);
	    double roll, pitch, yaw;
	    m.getRPY(roll, pitch, yaw);

	    // Combined roll, pitch and yaw. For now only the latest values are kept
	    double troll, tpitch, tyaw;
	    troll = roll;
	    tpitch = pitch;
	    tyaw = yaw;

		// Odometry translation
	    double tx, ty, tz;
	    tx = x;
	    ty = y;
	    tz = z;

	    // Subtract the initial values so the rotation starts from zero
		tf2::Matrix3x3 m33(q1);
	    m33.getRPY(roll, pitch, yaw);

	    troll = troll - roll;
	    tpitch = tpitch - pitch;
	    tyaw = tyaw - yaw;

	    tx = tx - sBtx;
	    ty = ty - sBty;
	    tz = tz - sBtz;

		cout << "Body translation x, y, z = " << tx << ", " << ty << ", " << tz << endl;
		cout << "Body rotation in euler deg x, y, z = " << troll * RAD2DEG  << ", " << tpitch * RAD2DEG << ", " << tyaw * RAD2DEG << endl;

		// The odometry translation and rotation are known at this point. They give the body part of the camera pose

		// Store the odometry pose for TFManagement
		odom_point.x = tx;
		odom_point.y = ty;
		odom_point.z = tz;
		odom_q.setRPY(troll, tpitch, tyaw);

	}

}

bool MoveNao::InitializeOdom(const nav_msgs::Odometry::ConstPtr& msg)
{

	// Initial odometry translation
	sBtx = msg->pose.pose.position.x;
	sBty = msg->pose.pose.position.y;
	sBtz = msg->pose.pose.position.z;

	double roll, pitch, yaw;

    // Initial odometry rotation
	double sBrx = msg->pose.pose.orientation.x;
	double sBry = msg->pose.pose.orientation.y;
	double sBrz = msg->pose.pose.orientation.z;
	double sBrw = msg->pose.pose.orientation.w;

	// Body pose in the odometry frame
    tf2::Quaternion qInit3(sBrx, sBry, sBrz, sBrw);
    q3 = qInit3;

    cout << "Initialzed Odom Frame values!" << endl;
    return true;

}

// Movement thread, meant for future autonomous exploration
void MoveNao::Navigation(const float &mover_loop_rate)
{

	ros::Rate loop_rate(mover_loop_rate);

	while (ros::ok())
	{

	}

    while (ros::ok())
    {

    	loop_rate.sleep();
		
	}

}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "mover_node");
  MoveNao nao_move;

  std::thread MoveThread (&MoveNao::Navigation, &nao_move, nao_move.setting_loop_rate);

  ros::spin();

  MoveThread.join();

  return(0);
}

