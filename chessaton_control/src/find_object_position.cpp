#include "../include/find_object_position.hpp"

#include <image_transport/image_transport.hpp>

#include <iostream>


namespace Chessaton {

FindObjectPosition::FindObjectPosition() : Node("find_object_position") {
    // Declare parameters
    this->declare_parameter<std::string>("image_topic", DEFAULT_IMAGE_TOPIC);
    this->declare_parameter<std::string>("cloud_topic", DEFAULT_CLOUD_TOPIC);

    // Get the runtime value, if not then default
    image_topic_ = this->get_parameter("image_topic").as_string();
    cloud_topic_ = this->get_parameter("cloud_topic").as_string();
}

FindObjectPosition::~FindObjectPosition() {
    // clean up opecv windows
    cv::destroyAllWindows();
}

void FindObjectPosition::initialize() {
    it_ = std::make_unique<image_transport::ImageTransport>(shared_from_this());
    
    // Setup subscribers
    image_sub_.subscribe(
        shared_from_this().get(),
        image_topic_,
        "raw",
        rclcpp::QoS(1).get_rmw_qos_profile()
    );
    cloud_sub_ = std::make_unique<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>(
        shared_from_this().get(),
        cloud_topic_,
        rclcpp::QoS(1).get_rmw_qos_profile()
    );

    // Setup synchronizer
    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
        SyncPolicy(10), image_sub_, *cloud_sub_
    );
    
    sync_->registerCallback(std::bind(
        &FindObjectPosition::synchronized_callback,
        this,
        std::placeholders::_1,
        std::placeholders::_2
    ));
    
    FindObjectPosition::tf_buffer = std::make_unique<tf2_ros::Buffer>(shared_from_this().get()->get_clock());
    FindObjectPosition::tf_listner.reset(new tf2_ros::TransformListener(*tf_buffer));

    auto service_callback = std::bind(
        &FindObjectPosition::get_positions, // Pointer to the member function
        this,                 // The object instance (as a shared_ptr)
        std::placeholders::_1,              // Placeholder for the first argument (request)
        std::placeholders::_2               // Placeholder for the second argument (response)
    );
    service_ = shared_from_this()->create_service<chessaton_interfaces::srv::BoxPositions>("box_positions", service_callback);

    RCLCPP_INFO(get_logger(), "FindObjectPosition initialized");
}

void FindObjectPosition::show_image(std::string windowName, cv::Mat image) {
    cv::namedWindow(windowName);
    cv::imshow(windowName, image);
    cv::waitKey(3);
}

void FindObjectPosition::synchronized_callback(
    const sensor_msgs::msg::Image::ConstSharedPtr& image,
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr& pCloud) {
    
    cv_bridge::CvImagePtr cv_ptr;
    cv::Point2f box_centroid;
    cv::Point2f target_centroid;
    const std::string from_frame = "camera_link_optical";
    const std::string to_frame = "world";

    try {
        cv_ptr = cv_bridge::toCvCopy(image, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception & e) {
        RCLCPP_ERROR(this->get_logger(), "Could not convert from '%s' to 'bgr8'.", image->encoding.c_str());
 
    }

    // show_image("normal view", cv_ptr->image);
    cv::Mat canny_output = find_objects(cv_ptr->image);

    std::vector<cv::Point2f> centroids = extract_centroids(canny_output);

    box_centroid = centroids[0];
    target_centroid = centroids[1];

    geometry_msgs::msg::Point box_position_camera_frame = pixel_to_3d_point(pCloud, box_centroid.x, box_centroid.y);
    geometry_msgs::msg::Point target_position_camera_frame = pixel_to_3d_point(pCloud, target_centroid.x, target_centroid.y);
    
    std::lock_guard<std::mutex> lock(mutex_);
    box_position_base_frame_ = transform_between_frames(box_position_camera_frame, from_frame, to_frame);
    target_position_base_frame_ = transform_between_frames(target_position_camera_frame, from_frame, to_frame);

    // std::cout << "3d box position base frame: x " << box_position_base_frame.x << " y " << box_position_base_frame.y << " z " << box_position_base_frame.z << std::endl;
    // std::cout << "3d target position base frame: x " << target_position_base_frame.x << " y " << target_position_base_frame.y << " z " << target_position_base_frame.z << std::endl;
}

cv::Mat FindObjectPosition::find_objects(cv::Mat cameraImage) {
    cv::Mat hsv_image, processed_hsv, processed, gray, shadow_mask, edges;

    // equalize value of HSV format to in crease contrast and remove shadow blurrs at edges.
    // equalizeHist works fine and uses less resource but for better detection CLAHE can be used.
    cv::cvtColor(cameraImage, hsv_image, cv::COLOR_BGR2HSV);
    std::vector<cv::Mat> hsv_channels;
    cv::split(hsv_image, hsv_channels);
    // cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(8.0, cv::Size(55, 55));
    // clahe->apply(hsv_channels[2], hsv_channels[2]);
    cv::equalizeHist(hsv_channels[2], hsv_channels[2]);
    cv::merge(hsv_channels, processed_hsv);
    // show_image("equalized HSV view", processed_hsv);

    cv::cvtColor(processed_hsv, processed, cv::COLOR_HSV2BGR);
    // show_image("equalized view", processed);

    // Gray scale and edge detection on shadow-reduced hsv image
    cv::cvtColor(processed_hsv, gray, cv::COLOR_BGR2GRAY);
    cv::threshold(gray, shadow_mask, 100, 255, cv::THRESH_BINARY_INV);
    cv::Mat kernel1 = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(15,15));
    cv::morphologyEx(shadow_mask, shadow_mask, cv::MORPH_CLOSE, kernel1);
    gray.setTo(128, shadow_mask); // flatten dark regions
    cv::Mat blurred, background, normalized;

    // Large kernel to capture lighting gradients
    cv::Mat kernel2 = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(200, 200));
    cv::morphologyEx(gray, background, cv::MORPH_OPEN, kernel2);

    cv::subtract(gray, background, normalized);
    cv::normalize(normalized, gray, 0, 255, cv::NORM_MINMAX);
    show_image("gray scale view", gray);

    cv::Canny(gray, edges, 20, 60);
    // show_image("edges view", edges);

    // Morphology to clean up
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(edges, edges, cv::MORPH_CLOSE, kernel);
    show_image("edge rect view", edges);

    return edges;
}

std::vector<cv::Point2f> FindObjectPosition::extract_centroids(cv::Mat cannyOutput) {
    // detect the contours on the binary image using cv2.CHAIN_APPROX_NONE
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(cannyOutput, contours, hierarchy, cv::RETR_TREE, cv::CHAIN_APPROX_SIMPLE);
    cv::RNG rng(12345);
    cv::Mat drawingt = cv::Mat::zeros( cannyOutput.size(), CV_8UC3 );
    std::vector<cv::Point> approx_contour;
    std::vector<std::vector<cv::Point>> valid_contours;
    std::vector<std::vector<cv::Point>> bigBoxContours;
    std::vector<std::vector<cv::Point>> smallBoxContours;
    std::vector<cv::Rect> boundRect( contours.size() );
    std::vector<cv::Point2f> result;

    // robot arm bounding box
    cv::Rect robot_roi(
        cannyOutput.cols/2 - 60,  // x
        cannyOutput.rows/2 - 70,  // y
        120,                  // width
        290                   // height
    );

    for( size_t i = 0; i< contours.size(); i++ ) {
        // finding valid areas
        cv::approxPolyDP(contours[i], approx_contour, 0.02*cv::arcLength(contours[i],true), true);

        // Check aspect ratio for squares (which is the top side of the boxes)
        cv::Rect bounding_box = cv::boundingRect(contours[i]);
        double aspect = (double)bounding_box.width / bounding_box.height;
        if (aspect < 0.85 || aspect > 1.05) continue;  // roughly square

        // If no intersection with robot area, keep it
        if ((bounding_box & robot_roi).area() == 0) {
            valid_contours.push_back(approx_contour);
        }
    }

    for( size_t i = 0; i< valid_contours.size(); i++ ) {
        // we are trying to find cubes or squares therefore we limit the contours 
        if ((valid_contours[i].size() < 12) && (valid_contours[i].size() > 3)) {
            boundRect[i] = cv::boundingRect(valid_contours[i]);
            // simple and naive way to detect the big square table and the small blue square object according to their area  
            if(boundRect[i].area() > 2000) {
                bigBoxContours.push_back(valid_contours[i]);
            } else if ((boundRect[i].area() > 80) && (boundRect[i].area() < 900)) {
                smallBoxContours.push_back(valid_contours[i]);
            }

            cv::Scalar color = cv::Scalar( rng.uniform(0, 256), rng.uniform(0,256), rng.uniform(0,256) );
            cv::drawContours(drawingt, valid_contours, (int)i, color, 2, cv::LINE_8, hierarchy, 0);
        }

    }

    show_image( "valid_contours", drawingt );

    int sc = smallBoxContours.size();
    // get the moments
    std::vector<cv::Moments> smallMu(smallBoxContours.size());
    for( int i = 0; i<(int)smallBoxContours.size(); i++ )
    { smallMu[i] = cv::moments( smallBoxContours[i], false ); }
    // get the centroid of figures.
    std::vector<cv::Point2f> smallCentroids(smallBoxContours.size());
    for( int i = 0; i<(int)smallBoxContours.size(); i++) {
        if (smallMu[i].m00 != 0) {
            float centroid_x = smallMu[i].m10/smallMu[i].m00;
            float centroid_y = smallMu[i].m01/smallMu[i].m00;
            smallCentroids[i] = cv::Point2f(centroid_x, centroid_y);
        } else {
            sc--;
        }
    }

    cv::Point2f zero(0.0f, 0.0f);
    cv::Point2f sum  = std::accumulate(smallCentroids.begin(), smallCentroids.end(), zero);
    cv::Point2f small_mean_point(sum.x / sc, sum.y / sc);
    result.push_back(small_mean_point);

    int bc = bigBoxContours.size();
    // get the moments
    std::vector<cv::Moments> bigMu(bigBoxContours.size());
    for( int i = 0; i<(int)bigBoxContours.size(); i++ )
    { bigMu[i] = cv::moments( bigBoxContours[i], false ); }
    // get the centroid of figures.
    std::vector<cv::Point2f> bigCentroids(bigBoxContours.size());
    for( int i = 0; i<(int)bigBoxContours.size(); i++) {
        // ignoring the contours that are disjointed and require another way to find their centroids. 
        if (bigMu[i].m00 != 0) {
            float centroid_x = bigMu[i].m10/bigMu[i].m00;
            float centroid_y = bigMu[i].m01/bigMu[i].m00;
            bigCentroids[i] = cv::Point2f(centroid_x, centroid_y);
        } else {
            bc--;
        }
    }

    sum  = std::accumulate(bigCentroids.begin(), bigCentroids.end(), zero);
    cv::Point2f big_mean_point(sum.x / bc, sum.y / bc);
    result.push_back(big_mean_point);


    // draw findal contours
    cv::Mat drawing(cannyOutput.size(), CV_8UC3, cv::Scalar(255,255,255));

    for( int i = 0; i<(int)bigBoxContours.size(); i++ ) {
        cv::Scalar color = cv::Scalar(0,151,100); // B G R values
        cv::drawContours(drawing, bigBoxContours, (int)i, color, 2, 8, hierarchy, 0, cv::Point());
        cv::circle( drawing, bigCentroids[i], 4, color, -1, 8, 0 );
    }
    for( int i = 0; i<(int)smallBoxContours.size(); i++ ) {
        if (smallMu[i].m00 != 0) {
            cv::Scalar color = cv::Scalar(167,151,0); // B G R values
            cv::drawContours(drawing, smallBoxContours, (int)i, color, 2, 8, hierarchy, 0, cv::Point());
            cv::circle( drawing, smallCentroids[i], 4, color, -1, 8, 0 );
        }
    }

    // show final result.
    cv::namedWindow( "centers");
    cv::imshow( "centers", drawing );
    cv::waitKey(3);

    return result;
}

geometry_msgs::msg::Point FindObjectPosition::pixel_to_3d_point(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& pCloud,
                  const int u, const int v) {
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*pCloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*pCloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*pCloud, "z");
    geometry_msgs::msg::Point p;

    p.x = *(iter_x + (640 * v + u));
    p.y = *(iter_y + (640 * v + u));
    p.z = *(iter_z + (640 * v + u));

    return p;
}

geometry_msgs::msg::Point FindObjectPosition::transform_between_frames(geometry_msgs::msg::Point p,
                                                   const std::string from_frame,
                                                   const std::string to_frame) {
    geometry_msgs::msg::PoseStamped input_pose_stamped;
    input_pose_stamped.pose.position = p;
    input_pose_stamped.header.frame_id = from_frame;
    input_pose_stamped.header.stamp = shared_from_this().get()->get_clock()->now();

    geometry_msgs::msg::PoseStamped output_pose_stamped = FindObjectPosition::tf_buffer->transform(input_pose_stamped, to_frame);

    return output_pose_stamped.pose.position;
}

// service call response
bool FindObjectPosition::get_positions(std::shared_ptr<chessaton_interfaces::srv::BoxPositions::Request>  req,
                    std::shared_ptr<chessaton_interfaces::srv::BoxPositions::Response> res) {
        std::lock_guard<std::mutex> lock(mutex_);
        res->box_position = box_position_base_frame_;
        res->target_position = target_position_base_frame_;

        // TODO: process of the images should be removed from callback functions of subscriptions
        // so that the program doesn't slow down. for now an ugly solution has implemented which 
        // will kill the node after responding to request satisfying our one time use of the service
        // but if we were going to make it a general process we have to change it to structure priorly mentioned.
        // node.reset();
        // std::cout << "node reset???" << std::endl;
        // Shutdown ROS
        // rclcpp::shutdown();

        return true;
}

};