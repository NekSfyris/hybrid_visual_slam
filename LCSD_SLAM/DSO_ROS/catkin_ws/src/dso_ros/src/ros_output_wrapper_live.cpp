#include <dso_ros/ros_output_wrapper.h>

using namespace dso_ros;

ROSOutputWrapper::ROSOutputWrapper(ros::NodeHandle& n, ros::NodeHandle& n_private):
        wait_counter(0), oldest_active_KF_ID_prev(-1),oldest_KF_age(0), previously_skipped_KF_ID(-1)
{
    dso_KF_ID_calib_pose_points_pub = n.advertise<std_msgs::Float32MultiArray>("KF_ID_calib_pose_points", 10);
    dso_current_pose_pub = n.advertise<std_msgs::Float64MultiArray>("current_pose", 10);
    dso_active_poses_pub = n.advertise<std_msgs::Float64MultiArray>("active_poses", 10);
    dso_inlier_points_pub = n.advertise<std_msgs::Float64MultiArray>("inlier_points", 10);
    dso_full_stop_pub = n.advertise<std_msgs::Empty>("tracking_lost",1);

    GUI = false;

    dso_GUI_for_my_system_sub = n.subscribe("display_GUI_for_my_system", 10, &ROSOutputWrapper::GrabDisplayGUI, this);

}

ROSOutputWrapper::~ROSOutputWrapper()
{
  ROS_INFO("ROSOutputPublisher destroyed\n");
}

void ROSOutputWrapper::GrabDisplayGUI(const std_msgs::Empty &msg)
{
    GUI = true;
}

void ROSOutputWrapper::publishDsoKeyframeStuff(std::vector<dso::FrameHessian*>& frames,
                                        bool final, dso::CalibHessian* HCalib)
{
    std::vector<int> KF_ID_vec;
    std::vector<float> points;
    int marginalized_KF_ID = -1;
    std::vector<float> marginalized_pose(12,0.0);

    int oldest_active_KF_ID = -1;
    std::vector<float> oldest_active_pose(12,0.0);

    std_msgs::Float64MultiArray dso_active_poses_msg;
    std_msgs::Float64MultiArray dso_inlier_points_msg;

    int frame_count = 0;

    // Step 1. Collect the estimation results from DSO

    for (dso::FrameHessian* f : frames) // For every active and marginalized keyframe
    {
        // Collect the keyframe pose
        const Eigen::Matrix<Sophus::SE3Group<double>::Scalar, 3, 4> mTwc = f->shell->camToWorld.matrix3x4();

        for (size_t i =0, size = mTwc.size(); i< size; i++)
        {
            dso_active_poses_msg.data.push_back(*(mTwc.data()+i));
        }

        // Collect the keyframe ID if it is new
        int KF_id = f->shell->incoming_id;

        auto iterator_ID = std::find(
                                KF_ID_vec.begin(),
                                KF_ID_vec.end(),
                               KF_id);

        if (iterator_ID == KF_ID_vec.end())
        {
            KF_ID_vec.push_back(KF_id);
        }

        if(KF_id > previously_skipped_KF_ID)
            frame_count++;

        // Collect active and marginalized points
        std::vector<dso::PointHessian*> pointHessiansInliers = f->pointHessians;
        pointHessiansInliers.insert(
               pointHessiansInliers.end(),
               f->pointHessiansMarginalized.begin(),
               f->pointHessiansMarginalized.end());

        for (dso::PointHessian* p : pointHessiansInliers)
        {
           // Reject points with negative inverse depth
           if (p->idepth_scaled < 0)
               continue;

           float depth = 1.0f / p->idepth_scaled;
           float idepth_var = (1.0f / (p->idepth_hessian+0.01));
           float idepth_var_relative = idepth_var*depth*depth; // Relative variance, the squared ratio of inverse depth deviation to inverse depth

           // Same threshold as PangolinDSOViewer.cpp
           float my_scaledTH = 0.001;
           float my_absTH = 0.001;
           float my_minRelBS = 0.1;

           // Reject points whose inverse depth variance is too high, in relative or absolute terms
           if(idepth_var_relative > my_scaledTH || idepth_var > my_absTH)
               continue;

           // Reject points observed with too short a baseline
           if(p->maxRelBaseline < my_minRelBS)
               continue;

           float u = p->u;
           float v = p->v;
           float color = p->color[0];
           float fx = HCalib->fxl();
           float fy = HCalib->fyl();
           float cx = HCalib->cxl();
           float cy = HCalib->cyl();

           float x_c = (u - cx)/fx*depth;
           float y_c = (v - cy)/fy*depth;
           float z_c = depth;

           float x_w =
                   mTwc(0,0)*x_c
                   + mTwc(0,1)*y_c
                   + mTwc(0,2)*z_c
                   + mTwc(0,3);
           float y_w =
                   mTwc(1,0)*x_c
                   + mTwc(1,1)*y_c
                   + mTwc(1,2)*z_c
                   +mTwc(1,3);
           float z_w =
                   mTwc(2,0)*x_c
                   + mTwc(2,1)*y_c
                   + mTwc(2,2)*z_c
                   + mTwc(2,3);

           points.push_back(x_w);
           points.push_back(y_w);
           points.push_back(z_w);
           points.push_back(idepth_var);

        }

        if (final) // Marginalized keyframe
        {
            // Store the marginalized keyframe ID and pose as 13 values, the ID followed by the 12 pose entries

            marginalized_KF_ID = KF_id;

            marginalized_pose.clear();
            for (size_t i =0, size = mTwc.size(); i< size; i++)
            {
                marginalized_pose.push_back(*(mTwc.data()+i));
            }

        }

        if (!final && frame_count==1)
        {
            oldest_active_KF_ID = KF_id;
            oldest_active_pose.clear();
            for (size_t i =0, size = mTwc.size(); i< size; i++)
            {
                oldest_active_pose.push_back(*(mTwc.data()+i));
            }

        }

    }

    // Step 2. Publish the poses of active keyframes and active points, for visualisation only

    if (!final && GUI)
    {
        dso_active_poses_pub.publish(dso_active_poses_msg);

        dso_inlier_points_msg.data.insert(dso_inlier_points_msg.data.end(), points.begin(), points.end());
        dso_inlier_points_pub.publish(dso_inlier_points_msg);
    }

    // Step 3. Update the age of the oldest active keyframe and decide whether to wait
    // for its marginalization or use the current pose and points

    if (!final && frames.size() == dso::setting_maxFrames+1 && !points.empty())
    {
        if (oldest_active_KF_ID == oldest_active_KF_ID_prev)
            oldest_KF_age++;
        else
        {
            oldest_KF_age = 0;
            oldest_active_KF_ID_prev = oldest_active_KF_ID;
        }

        if (oldest_KF_age == 5)
        {
            std::cout << "Oldest active keyframe's age = " << oldest_KF_age <<". Just use it even though not marginalized.." << std::endl;
            marginalized_KF_ID = oldest_active_KF_ID;
            marginalized_pose = oldest_active_pose;

            oldest_KF_age = 0;
            oldest_active_KF_ID_prev = oldest_active_KF_ID;
            previously_skipped_KF_ID = oldest_active_KF_ID;

        }
    }

    // Step 4. Publish everything to the feature based module

    // Message layout. The number of keyframes N, then N keyframe IDs, then the marginalized
    // keyframe ID or -1, then fx fy cx cy, then 12 pose values for the marginalized or most recent
    // keyframe column by column (zeros if there is none), then x y z of each point

    std_msgs::Float32MultiArray dso_KF_ID_calib_pose_points_msg;

    std::sort(KF_ID_vec.begin(), KF_ID_vec.end());
    dso_KF_ID_calib_pose_points_msg.data.push_back(KF_ID_vec.size());
    dso_KF_ID_calib_pose_points_msg.data.insert(dso_KF_ID_calib_pose_points_msg.data.end(), KF_ID_vec.begin(), KF_ID_vec.end());
    dso_KF_ID_calib_pose_points_msg.data.push_back(marginalized_KF_ID);
    dso_KF_ID_calib_pose_points_msg.data.push_back(HCalib->fxl());
    dso_KF_ID_calib_pose_points_msg.data.push_back(HCalib->fyl());
    dso_KF_ID_calib_pose_points_msg.data.push_back(HCalib->cxl());
    dso_KF_ID_calib_pose_points_msg.data.push_back(HCalib->cyl());
    dso_KF_ID_calib_pose_points_msg.data.insert(dso_KF_ID_calib_pose_points_msg.data.end(), marginalized_pose.begin(), marginalized_pose.end());
    dso_KF_ID_calib_pose_points_msg.data.insert(dso_KF_ID_calib_pose_points_msg.data.end(), points.begin(), points.end());

    dso_KF_ID_calib_pose_points_pub.publish(dso_KF_ID_calib_pose_points_msg);

}

void ROSOutputWrapper::publishFullStop()
{
    dso_full_stop_pub.publish(std_msgs::Empty());
    std::cout << "Sending Full Stop signal !!" << std::endl;
}

void ROSOutputWrapper::publishCamPose(dso::FrameShell* frame,
                                      dso::CalibHessian* HCalib)
{
    if (GUI)
    {
        const Eigen::Matrix<Sophus::SE3Group<double>::Scalar, 3, 4> mTwc = frame->camToWorld.matrix3x4();

        std_msgs::Float64MultiArray dso_current_pose_msg;

        for (size_t i =0, size = mTwc.size(); i< size; i++)
        {
            dso_current_pose_msg.data.push_back(*(mTwc.data()+i));
        }

        dso_current_pose_pub.publish(dso_current_pose_msg);
    }

}

void ROSOutputWrapper::pushLiveFrame(dso::FrameHessian* image)
{
  // Can be used to get the raw image and intensity pyramid
}

void ROSOutputWrapper::pushDepthImage(dso::MinimalImageB3* image)
{
  // Can be used to get the raw image with a depth overlay
}
bool ROSOutputWrapper::needPushDepthImage()
{
  return false;
}

void ROSOutputWrapper::pushDepthImageFloat(dso::MinimalImageF* image,
                                           dso::FrameHessian* KF)
{
}
