/*
 * Records images from the NAO top camera together with a times.txt file of timestamps
 * and exposure times, for photometric calibration with TUM mono_dataset_code.
 */

#include "dataset_maker.h"

ImageConverter::ImageConverter(): color_code(0), max_images(0), dataset_file_path(""), out_dir(0), img_dir(0), min_exposure(0), max_exposure(0), file_format(1), touched(0)
{

	nh.param<std::string>("dataset_maker/dataset_file_path", dataset_file_path, "/tmp/"); // Folder for the images and times.txt
    nh.param<int>("dataset_maker/color_code", color_code, 1); // 0 for RGB, 1 for grayscale
    nh.param<int>("dataset_maker/max_images", max_images, 1500); // Number of images to record
    nh.param<double>("dataset_maker/min_exposure", min_exposure, 0.5);
    nh.param<double>("dataset_maker/max_exposure", max_exposure, 20);
    nh.param<int>("dataset_maker/file_format", file_format, 1); // 0 for PNG, 1 for JPG
    nh.param<double>("dataset_maker/fixed_exposure", fixed_exposure, 333); // 333 for vignette calibration with a locked exposure, -1 to log the swept exposure for response calibration

    if(max_images>99999)
    {
    	printf("--max_images-- can be at most 99999! Please change the value in the launch file..\n");
    	exit(1);
    }

    std::cout << "!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;
    std::cout << "	color_code = " << color_code << std::endl;
    std::cout << "	max_images = " << max_images << std::endl;
    std::cout << "	dataset_file_path = " << dataset_file_path << std::endl;

    std::cout << "	min_exposure = " << min_exposure << std::endl;
    std::cout << "	max_exposure = " << max_exposure << std::endl;
    std::cout << "	file_format = " << file_format << std::endl;
    std::cout << "!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;

	initFrame = false;

	initializer();

	// Camera images from the robot
	image_sub_ = nh.subscribe("/naoqi_driver/camera/front/image_raw", 10, &ImageConverter::imageCb, this);

	head_sub_ = nh.subscribe("/naoqi_driver/head_touch", 10, &ImageConverter::headButton, this);

	cv::namedWindow(OPENCV_WINDOW);

}

ImageConverter::~ImageConverter()
{
	cv::destroyWindow(OPENCV_WINDOW);
}

void ImageConverter::headButton(const naoqi_bridge_msgs::HeadTouch& headtouch_msg)
{

	if(headtouch_msg.state == 1)
		touched = 1;

	head_sub_.shutdown();

}

void ImageConverter::imageCb(const sensor_msgs::ImageConstPtr& img)
{

	// Runs once, on the first frame, to set up the recording
    if(initFrame==false)
    {

        headerStartFrame_ID=img->header.seq;
        frame_ID=0;
        global_count=0;
        exposure=0; // Starting exposure value
        min_exposure = exposure;

        // Ready to start recording
        if(touched==1)
        {

        	// Open times.txt
        	myfile.open(times_path.c_str());

        	initFrame=true;

        }

    }
    else
    {

		cv_bridge::CvImagePtr cv_ptr;

		// Check the incoming image encoding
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

	    header = img->header;

	    // Convert to the colour format requested
	    if (color_code==1)
	    {

		    // Convert the image to grayscale
		    cv::cvtColor(cv_ptr->image,img_conv,CV_BGR2GRAY);
		    cv_ptr->image = img_conv;
		    cv_ptr->encoding = "mono8";// The encoding has to be set explicitly

		    assert(cv_ptr->image.type() == CV_8U);
		    assert(cv_ptr->image.channels() == 1);
	    
	    }

	    int digit_num = 1;
	    std::string image_id;

	    // Count the digits of the image number
	    // so the file name can be padded with zeros
	    while ( frame_ID /= 10 )
	   	{
			digit_num++;
	   	}

	   	// Add the leading zeros
	   	int i = IMAGE_MAX_SIZE - digit_num;
	   	for(i; i>0; i--)
	   	{
	   		image_id = image_id + boost::lexical_cast<string>("0");
	   	}

	   	// Complete the file name
	  	string s1 = lexical_cast<string>(global_count); 
		image_id = image_id + s1;

		if(file_format==0)
			image_path = folder_path + image_id + ".png";
		else
			image_path = folder_path + image_id + ".jpg";
	    global_count += 1;

	   	// Save the image
	    if(!cv::imwrite( image_path, cv_ptr->image ))
	    {
	    	std::cout << "Error saving image with id = " << image_id << std::endl;
	    }

	    // Exposure follows the same steps as the Choregraphe exposure sweep
	    exposure += 0.5;

	    // Add this image to times.txt
	    timesFillFunc(image_id, header, exposure);

	    cv::imshow(OPENCV_WINDOW, cv_ptr->image);
	    cv::waitKey(2);// Show the frame for 2 ms

	    frame_ID = ( img->header.seq + 1 ) - headerStartFrame_ID;// Frame ID follows the image sequence number sent by the robot

	    std::cout << "Image : " << global_count << std::endl;

	    // Stop once enough images have been recorded
	    if(global_count >= max_images)
	    	finish();

    }

}

void ImageConverter::initializer()
{

	// Create the dataset folder
	folder_name = "my_dataset";
	folder_path = dataset_file_path + folder_name + "/";
	out_dir = system(("mkdir -p " + folder_path).c_str());
	if ( out_dir == -1 )
	{
	    printf("Error creating directory!\n");
	    exit(1);
	}
	else
		printf("	Created new directory!\n");

	// Create times.txt in that folder
  	
  	times_path = folder_path + "times.txt";
	file_path = times_path.c_str();
  	std::ofstream file(file_path);
  	if(file.fail()) // If the file cannot be opened, the folder probably does not exist
	{
		printf("Failed to create times.txt!\n");
		exit(1);
	}
	else
  		printf("	Created times.txt in directory!\n");

	// Create the image folder
	folder_name = "images";
	folder_path = folder_path + folder_name + "/";
	img_dir = system(("mkdir -p " + folder_path).c_str());
	if ( img_dir == -1 )
	{
	    printf("Error creating images folder!\n");
	    exit(1);
	}
	else
		printf("	Created new images folder!\n");

	std::cout << "!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;

}

void ImageConverter::timesFillFunc(string id, std_msgs::Header& header, double exposure_time)
{

	// Each line of times.txt holds the image ID, the timestamp and the exposure time in ms
	// Vignette calibration uses a locked exposure, so every frame gets the same value.
	// Response calibration sweeps the exposure, so the swept value is logged instead.
	if (fixed_exposure >= 0)
		exposure_time = fixed_exposure;

	myfile << id << " " << header.stamp << " " << exposure_time/10 << std::endl ;

}

void ImageConverter::finish()
{

	std::cout << std::endl << "Dataset has been successfully created and is now ready to use!" << std::endl << "Keep cool!" << std::endl;

	// Close times.txt
	myfile.close();

	// Stop the node
	ros::shutdown();

}

int main(int argc, char** argv)
{
	ros::init(argc, argv, "dataset_maker");
    ImageConverter dmaker;
    ros::spin();
    return(0);
}

