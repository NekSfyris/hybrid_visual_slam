#include <dso_ros/dso_node.h>
#include <dso_ros/ros_output_wrapper.h>

int main(int argc, char **argv)
{

    ros::init(argc, argv, "dso_live");
    ros::NodeHandle nh;
    ros::NodeHandle nh_private("~");
    ros::MultiThreadedSpinner spinner(1);

    dso_ros::DsoNode node(nh, nh_private);
    node.setting_loop_rate = 15; // Hz

    std::thread publishThread(&dso_ros::DsoNode::PublishMarginalizedStuffFromDSO, &node, node.setting_loop_rate);
    spinner.spin();
    publishThread.join();

  return 0;
}

dso_ros::DsoNode::DsoNode(ros::NodeHandle &n, ros::NodeHandle &n_private)
  : nh(n)
  , nh_private(n_private)
  , image_file("")
  , calib_file("")
  , vignette_file("")
  , gamma_file("")
  , rectified_file("")
  , stats_file("")
  , initial_timestamp(0)
  , display_GUI_for_my_system(false)
  , full_system()// Used only when running on a live camera
  , undistorter()
{

    initParams();

    // Mode 1 runs the coupled system. Modes 2 and 3 only write rectified full or half resolution images

    if (mode == 1)
    {
        KF_ID_calib_pose_points_sub = n.subscribe("KF_ID_calib_pose_points", 10, &dso_ros::DsoNode::KF_ID_calib_pose_points_callback, this);

        display_GUI_for_my_system_sub = n.subscribe("display_GUI_for_my_system", 10, &dso_ros::DsoNode::Display_GUI_callback, this);

        marginalized_KF_time_image_calib_pose_points_pub = n.advertise<std_msgs::Float64MultiArray>("marginalized_KF_time_image_calib_pose_points", 10);

        reset_count_pub = n.advertise<std_msgs::Int64>("reset", 10);

        rectified_live_image_pub = n.advertise<sensor_msgs::Image>("image_rectified", 10);
    }
    else if (mode == 2 || mode ==3)
        rectified_live_image_pub = n.advertise<sensor_msgs::Image>("image_rectified", 10);

    dso::setting_desiredImmatureDensity = 600;
    dso::setting_desiredPointDensity = 800;
    dso::setting_minFrames = 4;
    dso::setting_maxFrames = 6;
    dso::setting_maxOptIterations = 4;
    dso::setting_minOptIterations = 1;
    dso::setting_logStuff = false;
    dso::setting_kfGlobalWeight = 1;

    dso::setting_pointLocalSmooth = false; // Keep false in this version
    dso::setting_patchRadius = 5; // Not used in this version

    dso::setting_onlyLogKFPoses = true;
    dso::setting_render_display3D = false;
    dso::setting_render_displayDepth = false;
    dso::setting_render_displayVideo = false;
    dso::setting_render_displayResidual = false;
    dso::setting_render_renderWindowFrames = false;
    dso::setting_render_plotTrackingFull = false;
    dso::setting_render_displayCoarseTrackingFull = false;

    original_setting_photometricCalibration = dso::setting_photometricCalibration;

    initFrame = false;

    Freader = new FolderReader(calib_file, gamma_file, vignette_file);
    Freader -> setGlobalCalibration(half_resolution);

    // Image size, needed when publishing marginalized keyframes to ORB-SLAM2
    image_h = Freader->getH();
    image_w = Freader->getW();
    image_h_half = Freader->getH()/2;
    image_w_half = Freader->getW()/2;

    full_system = new FullSystem();
    full_system->setGammaFunction(Freader->getPhotometricGamma());
    full_system->linearizeOperation = false;

    if (display_GUI)
    {
        if (half_resolution)
            full_system->outputWrapper.push_back(new dso::IOWrap::PangolinDSOViewer(Freader->getW()/2,Freader->getH()/2));
        else
            full_system->outputWrapper.push_back(new dso::IOWrap::PangolinDSOViewer(Freader->getW(),Freader->getH()));
    }
        
    if (mode==1)
        full_system->outputWrapper.push_back(new dso_ros::ROSOutputWrapper(nh, nh_private));

    // Camera topic to track. It defaults to the NAO top camera and can be changed with the image_topic parameter
    std::string image_topic;
    nh_private.param<std::string>("image_topic", image_topic, "/naoqi_driver/camera/front/image_raw");
    image_sub = n.subscribe<sensor_msgs::Image>(image_topic, 10, boost::bind(&dso_ros::DsoNode::imageCb, this, _1));

}

dso_ros::DsoNode::~DsoNode()
{
}

void dso_ros::DsoNode::imageCb(const sensor_msgs::ImageConstPtr &img)
{

    // Runs once, on the first frame, to set up the frame counter
    if(initFrame==false)
    {

        headerStartFrame_ID=img->header.seq;
        frame_ID=0;
        initFrame=true;

        // Used later to decide whether a frame should be skipped
        gettimeofday(&tv_startL, NULL);
        startedL = clock();
        sInitializerOffsetL=0;

        nSkippedFrames = 0;
        nTotalFramesAfterInit = 0;
        trackingStartTimestamp = 0;
        trackingEndTimestamp = 0;

        skipFrameL=false;

    }

    // A few initial frames are needed before reset works, otherwise the whole system can freeze at start

    cv_bridge::CvImagePtr cv_ptr;

    try
    {
        if (sensor_msgs::image_encodings::isColor(img->encoding))
        {
            cv_ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::BGR8);
        }
        else
        {
            cv_ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO8);
        }
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }

    // Convert the image to grayscale
    cv::cvtColor(cv_ptr->image,img_conv,CV_BGR2GRAY);
    cv_ptr->image = img_conv;
    cv_ptr->encoding = "mono8";// The encoding has to be set explicitly

    assert(cv_ptr->image.type() == CV_8U);
    assert(cv_ptr->image.channels() == 1);

    // Some cases need a full reset of the system
    if (dso::setting_fullResetRequested) {
        ROS_ERROR_STREAM("[DSO_ROS]: System reset requested (dso::setting_fullResetRequested) from DSO!");
        reset();
    } 
    else if (full_system->initFailed) {
        ROS_ERROR_STREAM("[DSO_ROS]: DSO init failed (full_system->initFailed) so we reset!");
        reset();
    }
    else if (full_system->isLost) {
        ROS_ERROR_STREAM("[DSO_ROS]: DSO is Lost (full_system->isLost) so we reset!");
        reset();
    }

    dso::MinimalImageB* img_new = new MinimalImageB((int)cv_ptr->image.cols, (int)cv_ptr->image.rows);

    // Copy the input image into img_new
    memcpy(img_new->data, (unsigned char *)cv_ptr->image.data , (int)cv_ptr->image.rows*(int)cv_ptr->image.cols);

    // Timestamp of the current image, taken from the message header
    double timestamp_double = cv_ptr->header.stamp.toSec();

    if (mode == 1) // Coupled system
    {

        struct timeval tv_beforeTracking, tv_afterTracking;

        // Geometric undistortion only. ORB-SLAM2 receives images without photometric correction
        dso::setting_photometricCalibration = 0;
        std::shared_ptr<dso::ImageAndExposure> geo_undist_img(Freader->getImageFromImageRaw(img_new, timestamp_double));
        dso::setting_photometricCalibration = original_setting_photometricCalibration;// Switch photometric calibration back on for DSO

        if (display_GUI_for_my_system)
        {
            sensor_msgs::ImageConstPtr rectified_live_image_msg;
            rectified_live_image_msg = ConvertImageAndExposure2ImagePtr(geo_undist_img, false);
            rectified_live_image_pub.publish(rectified_live_image_msg);
        }

        {
            std::unique_lock<std::mutex> lock(frame_sync_mtx);
            frame_ptrs_sync.push_back(geo_undist_img);
            frame_timestamps_sync.push_back(timestamp_double);
            frame_IDs_sync.push_back(frame_ID);
        }

        gettimeofday(&tv_beforeTracking, NULL);

        // DSO uses the photometrically corrected images
        std::shared_ptr<dso::ImageAndExposure> geo_dist_img(Freader->getImageFromImageRaw(img_new, timestamp_double));
        // Add the frame to DSO
        full_system->addActiveFrame(geo_dist_img.get(), frame_ID, half_resolution);

        gettimeofday(&tv_afterTracking, NULL);
        double trackingSecond = (tv_afterTracking.tv_sec-tv_beforeTracking.tv_sec) + (tv_afterTracking.tv_usec-tv_beforeTracking.tv_usec)/(1000.0f*1000.0f);
        double trackingMillisecond = trackingSecond*1000;

    }
    else if (mode == 2 || mode == 3) // Original DSO
    {
        // Geometric and photometric undistortion
        std::shared_ptr<dso::ImageAndExposure> full_undist_img(undistorter->undistort<unsigned char>(img_new, 1, timestamp_double, 1.0f));

        // Add the frame to DSO
        full_system->addActiveFrame(full_undist_img.get(), frame_ID, half_resolution);

        // Image height and width
        image_h = full_undist_img->h;
        image_w = full_undist_img->w;
        image_h_half = full_undist_img->h_half;
        image_w_half = full_undist_img->w_half;

    }
    else // Original ORB-SLAM2
    {
        // Geometric undistortion
       dso::setting_photometricCalibration = 0;
       std::shared_ptr<dso::ImageAndExposure> geo_undist_img(undistorter->undistort<unsigned char>(img_new, 1, timestamp_double, 1.0f));

       // Publish the rectified image
       sensor_msgs::ImageConstPtr rectified_live_image_msg = ConvertImageAndExposure2ImagePtr(geo_undist_img, half_resolution);
       rectified_live_image_pub.publish(rectified_live_image_msg);

    }

    frame_ID = ( img->header.seq + 1 ) - headerStartFrame_ID;// Frame ID follows the image sequence number sent by the robot

}

void dso_ros::DsoNode::Display_GUI_callback(const std_msgs::Empty &msg)
{
    display_GUI_for_my_system = true;
}

void dso_ros::DsoNode::KF_ID_calib_pose_points_callback(const std_msgs::Float32MultiArray& id_calib_pose_points)
{
    std::vector<float> ID_calib_pose_points_received = id_calib_pose_points.data;

    // Keyframe IDs
    int num_KFs = (int) ID_calib_pose_points_received.front();

    ID_calib_pose_points_received.erase(ID_calib_pose_points_received.begin());

    assert (num_KFs > 0);

    std::vector<int> KF_IDs_received;
    while (num_KFs > 0)
    {

        KF_IDs_received.push_back((int) ID_calib_pose_points_received.front());
        ID_calib_pose_points_received.erase(ID_calib_pose_points_received.begin());
        num_KFs--;

    }

    for (auto ID: KF_IDs_received)
    {

        auto it_KF_ID = std::find(KF_IDs_temp.begin(),KF_IDs_temp.end(),ID);
        
        if (it_KF_ID == KF_IDs_temp.end())
            KF_IDs_temp.push_back(ID);
    }

    // Marginalized keyframe ID, or the most recent one, with its calibration and pose
    int marginalized_KF_ID = (int) ID_calib_pose_points_received.front();
    ID_calib_pose_points_received.erase(ID_calib_pose_points_received.begin());

    bool marginalized = (marginalized_KF_ID == -1 ? false : true);

    std::vector<float> calib(ID_calib_pose_points_received.begin(),ID_calib_pose_points_received.begin()+4);
    ID_calib_pose_points_received.erase(ID_calib_pose_points_received.begin(),ID_calib_pose_points_received.begin()+4);

    std::vector<float> pose(ID_calib_pose_points_received.begin(),ID_calib_pose_points_received.begin()+12);
    ID_calib_pose_points_received.erase(ID_calib_pose_points_received.begin(),ID_calib_pose_points_received.begin()+12);

    if (marginalized)
    {
        marginalized_KF_IDs_temp.push_back(marginalized_KF_ID);
        marginalized_KF_calib_temp.push_back(calib);
        marginalized_KF_poses_temp.push_back(pose);
    }

    // Marginalized points
    std::vector<float> points = ID_calib_pose_points_received;
    ID_calib_pose_points_received.clear();
    for (auto p : points)
        marginalized_points_temp.push_back(p);

    if (marginalized)
    {
        marginalized_KF_points_temp.push_back(marginalized_points_temp);
        marginalized_points_temp.clear();
    }

}

void dso_ros::DsoNode::PublishMarginalizedStuffFromDSO(const float &publish_loop_rate)
{
    if (mode != 1)
        return;

    ros::Rate loop_rate(publish_loop_rate);
    int wait_counter = 0;

    while (ros::ok())
    {
        loop_rate.sleep();

        if (KF_IDs_temp.size() == 0) continue;

        bool new_KF_added = false;
        for (auto KF_ID : KF_IDs_temp)
        {
            if (KF_IDs_sync.empty())
            {
                KF_IDs_sync.push_back(KF_IDs_temp.back());
                new_KF_added = true;
                break;
            }
            else
            {
                auto it_KF_ID = std::find(
                                KF_IDs_sync.begin(),
                                KF_IDs_sync.end(),
                                KF_ID);
                if (it_KF_ID == KF_IDs_sync.end() && KF_ID > KF_IDs_sync.back())
                {
                    KF_IDs_sync.push_back(KF_ID);
                    new_KF_added = true;
                    break;
                }
            }
        }

        if (KF_IDs_sync.empty())
            continue;

        assert(KF_IDs_sync.back() > 0);

        {
            std::unique_lock<std::mutex> lock(frame_sync_mtx);

            if (frame_IDs_sync.size() != frame_ptrs_sync.size()
                    || frame_IDs_sync.size() != frame_timestamps_sync.size())
            {
                std::cout << "Error: frame_sync vectors size mismatch !!!" << std::endl;
                std::cout << "frame_IDs_sync.size() = " << frame_IDs_sync.size()  <<std::endl;
                std::cout << "frame_ptrs_sync.size() = " << frame_ptrs_sync.size()  <<std::endl;
                std::cout << "frame_timestamps_sync.size() = " << frame_timestamps_sync.size()  <<std::endl;
                continue;
            }

            assert(frame_IDs_sync.size() == frame_ptrs_sync.size());
            assert(frame_IDs_sync.size() == frame_timestamps_sync.size());
        }

        if (new_KF_added)
        {
            std::unique_lock<std::mutex> lock(frame_sync_mtx);

            auto it_frame_IDs_history = std::find(
                            frame_IDs_sync.begin(),
                            frame_IDs_sync.end(),
                            KF_IDs_sync.back());

            if (it_frame_IDs_history != frame_IDs_sync.end())
            {
                auto it_frame_images = frame_ptrs_sync.begin();
                advance(it_frame_images, std::distance(frame_IDs_sync.begin(), it_frame_IDs_history));
                KF_ptrs_sync.push_back(*it_frame_images);

                auto it_frame_timestamps = frame_timestamps_sync.begin();
                advance(it_frame_timestamps, std::distance(frame_IDs_sync.begin(), it_frame_IDs_history));
                KF_timestamps_sync.push_back(*it_frame_timestamps);

                // Drop frame IDs, timestamps and image pointers older than this keyframe
                frame_IDs_sync.erase(frame_IDs_sync.begin(), it_frame_IDs_history);
                frame_ptrs_sync.erase(frame_ptrs_sync.begin(), it_frame_images);

                frame_timestamps_sync.erase(frame_timestamps_sync.begin(), it_frame_timestamps);
            }
            else
            {
                std::cout << "Error: KF ID does not exist in frame ID list !!!" << std::endl;
                std::cout << "KF_IDs_sync.back() = " << KF_IDs_sync.back() << std::endl;
                std::cout << "frame_IDs_sync.front() = " << frame_IDs_sync.front() << std::endl;
                std::cout << "frame_IDs_sync.back() = " << frame_IDs_sync.back() << std::endl;
                assert(it_frame_IDs_history != frame_IDs_sync.end());
            }
        }

        if (!marginalized_KF_IDs_temp.empty()
                && !marginalized_KF_poses_temp.empty()
                && !marginalized_KF_calib_temp.empty()
                && !marginalized_KF_points_temp.empty())
        {
            marginalized_KF_IDs_sync.push_back(marginalized_KF_IDs_temp.front());
            marginalized_KF_IDs_temp.erase(marginalized_KF_IDs_temp.begin());

            marginalized_KF_calib_sync.push_back(marginalized_KF_calib_temp.front());
            marginalized_KF_calib_temp.erase(marginalized_KF_calib_temp.begin());

            marginalized_KF_poses_sync.push_back(marginalized_KF_poses_temp.front());
            marginalized_KF_poses_temp.erase(marginalized_KF_poses_temp.begin());

            marginalized_KF_points_sync.push_back(marginalized_KF_points_temp.front());
            marginalized_KF_points_temp.erase(marginalized_KF_points_temp.begin());
        }

        auto it_marginalized_ID = std::find(
                        marginalized_KF_IDs_sync.begin(),
                        marginalized_KF_IDs_sync.end(),
                        KF_IDs_sync.front());

        if (it_marginalized_ID != marginalized_KF_IDs_sync.end())
        {
            marginalized_KF_ID = KF_IDs_sync.front();

            double marginalized_timestamp = KF_timestamps_sync.front();
            std::vector<float> marginalized_img;

            std::vector<float> marginalized_img_full(KF_ptrs_sync.front()->image,
                            KF_ptrs_sync.front()->image + image_h*image_w);
            marginalized_img = marginalized_img_full;

            if ( marginalized_img.size() != image_h*image_w)
                assert(marginalized_img.size() == image_h*image_w);

            // Each vector needs its own iterator
            auto iterator_calib = marginalized_KF_calib_sync.begin();
            advance(iterator_calib, std::distance(marginalized_KF_IDs_sync.begin(), it_marginalized_ID));
            std::vector<float> marginalized_calib = *iterator_calib;

            auto iterator_pose = marginalized_KF_poses_sync.begin();
            advance(iterator_pose, std::distance(marginalized_KF_IDs_sync.begin(), it_marginalized_ID));
            std::vector<float> marginalized_pose = *iterator_pose;

            auto iterator_points = marginalized_KF_points_sync.begin();
            advance(iterator_points, std::distance(marginalized_KF_IDs_sync.begin(), it_marginalized_ID));
            std::vector<float> marginalized_points = *iterator_points;

            // Publish the marginalized keyframe
            // Timestamp first
            // Then image height and width
            // Then the image
            // Then the calibration fx fy cx cy
            // Then the pose
            // Then each point as x y z and its relative inverse depth variance
            std_msgs::Float64MultiArray marginalized_KF_time_image_calib_pose_points_msg;
            marginalized_KF_time_image_calib_pose_points_msg.data.push_back(marginalized_timestamp);

            marginalized_KF_time_image_calib_pose_points_msg.data.push_back(image_h);
            marginalized_KF_time_image_calib_pose_points_msg.data.push_back(image_w);
            marginalized_KF_time_image_calib_pose_points_msg.data.insert(
                    marginalized_KF_time_image_calib_pose_points_msg.data.end(),
                    marginalized_img.begin(),
                    marginalized_img.end());
            assert(marginalized_KF_time_image_calib_pose_points_msg.data.size() == image_h*image_w + 3);
            marginalized_KF_time_image_calib_pose_points_msg.data.insert(
                    marginalized_KF_time_image_calib_pose_points_msg.data.end(),
                                marginalized_calib.begin(),
                                marginalized_calib.end());
            marginalized_KF_time_image_calib_pose_points_msg.data.insert(
                    marginalized_KF_time_image_calib_pose_points_msg.data.end(),
                    marginalized_pose.begin(),
                    marginalized_pose.end());
            marginalized_KF_time_image_calib_pose_points_msg.data.insert(
                    marginalized_KF_time_image_calib_pose_points_msg.data.end(),
                    marginalized_points.begin(),
                    marginalized_points.end());
            marginalized_KF_time_image_calib_pose_points_pub.publish(marginalized_KF_time_image_calib_pose_points_msg);

            // Clean up
            KF_IDs_sync.erase(KF_IDs_sync.begin());
            KF_timestamps_sync.erase(KF_timestamps_sync.begin());
            KF_ptrs_sync.erase(KF_ptrs_sync.begin());
            marginalized_KF_IDs_sync.erase(it_marginalized_ID);
            marginalized_KF_calib_sync.erase(iterator_calib);
            marginalized_KF_poses_sync.erase(iterator_pose);
            marginalized_KF_points_sync.erase(iterator_points);

            wait_counter = 0;
        }
    }
}

void dso_ros::DsoNode::initParams()
{

    bool debug = nh_private.param<bool>("debug", false);
    if (debug) {
     dso::setting_debugout_runquiet = false;
     dso::setting_logStuff = true;
    } else {
     dso::setting_debugout_runquiet = true;
     dso::setting_logStuff = false;
    }

    nh_private.param<bool>("display_GUI", display_GUI, false);
    nh_private.param<double>("playback_speed", playbackSpeed, 1);
    nh_private.param<std::string>("image_file_path", image_file, "");
    nh_private.param<std::string>("calib_file_path", calib_file, "");
    nh_private.param<std::string>("vignette_file_path", vignette_file, "");
    nh_private.param<std::string>("gamma_file_path", gamma_file, "");
    nh_private.param<std::string>("rectified_file_path", rectified_file, "");
    nh_private.param<std::string>("stats_file_path", stats_file, "");
    nh_private.param<int>("mode", mode, 1); // 1 runs the coupled system, 2 and 3 only write rectified full or half resolution images
    nh_private.param<int>("dataset", dataset, 2); // Dataset format, 1 for EuRoC MAV and 2 for TUM monoVO
    nh_private.param<int>("sequence", sequence, 1); // Sequence number, only used for TUM monoVO

    std::cout << "!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;
    std::cout << "     mode = " << mode << std::endl;

    dso::setting_semiDirect = false;
    half_resolution = false;
    preRectification = false;

    if (mode == 1)
    {
       std::cout << "     Run my system" << std::endl;
       dso::setting_semiDirect = true;
       half_resolution = true;
    }
    else if (mode == 2)
    {
       std::cout << "     Gnerate Rectified full Resolution Images, sequence = " << sequence <<std::endl;
    }
    else if (mode == 3)
    {
       std::cout << "     Gnerate Rectified half Resolution Images, sequence = " << sequence << std::endl;
       half_resolution = true;
    }

    if (dataset == 2 && mode == 1)
    {
       std::cout << "     Do Photometric Calibration !" << std::endl;
       dso::setting_photometricCalibration = 2;
    }
    else
    {
       std::cout << "     Don't Do Photometric Calibration !" << std::endl;
       dso::setting_photometricCalibration = 0;
       dso::setting_affineOptModeA = 0;
       dso::setting_affineOptModeB = 0;
    }

    std::cout << "!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;
}

sensor_msgs::ImageConstPtr dso_ros::DsoNode::ConvertImageAndExposure2ImagePtr(std::shared_ptr<dso::ImageAndExposure> input, bool half_resolution)
{

    cv::Mat image_cv;

    if (half_resolution)
        image_cv = cv::Mat(input->h_half, input->w_half, CV_32FC1, input->image_half)*(1/254.0f);
    else
        image_cv = cv::Mat(input->h, input->w, CV_32FC1, input->image)*(1/254.0f);

    image_cv.convertTo(image_cv, CV_8UC1, 255.0f);// Scale back to 8 bit intensities
    std_msgs::Header header;// Message header with sequence number, time stamp and frame ID

    header.stamp = ros::Time(input->timestamp);

    // Wrap the OpenCV image so it can be published as a ROS image message
    cv_bridge::CvImage bridge_img(header, "mono8", image_cv);// Grayscale, 8 bits per pixel

    return bridge_img.toImageMsg();// Convert to a sensor_msgs Image
}

void dso_ros::DsoNode::reset()
{
    printf("RESETTING!\n");
    setting_fullResetRequested=false;

    std::vector<IOWrap::Output3DWrapper*> wraps = full_system->outputWrapper;
    delete full_system;

    for(IOWrap::Output3DWrapper* ow : wraps) ow->reset();

    full_system = new FullSystem();

    // Pass the inverse camera response to DSO
    full_system->setGammaFunction(Freader->getPhotometricGamma());
    full_system->linearizeOperation = false;

    full_system->outputWrapper = wraps;

    nSkippedFrames = 0;
    nTotalFramesAfterInit = 0;
    trackingStartTimestamp = 0;
    trackingTimes.clear();

    KF_IDs_temp.clear();

    KF_IDs_sync.clear();
    KF_timestamps_sync.clear();
    KF_ptrs_sync.clear();

    marginalized_KF_IDs_temp.clear();
    marginalized_KF_IDs_sync.clear();

    marginalized_KF_points_temp.clear();
    marginalized_KF_points_sync.clear();
    marginalized_points_temp.clear();

    marginalized_KF_calib_temp.clear();
    marginalized_KF_calib_sync.clear();

    marginalized_KF_poses_temp.clear();
    marginalized_KF_poses_sync.clear();

    reset_count_msg.data ++;
    reset_count_pub.publish(reset_count_msg);

    total_pub_count = 0;

    {
        std::unique_lock<std::mutex> lock(frame_sync_mtx);
        frame_IDs_sync.clear();
        frame_timestamps_sync.clear();
        frame_ptrs_sync.clear();
    }

}

