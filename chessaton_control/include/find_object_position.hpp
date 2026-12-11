#ifndef FIND_OBJECT_POSITION_HPP
#define FIND_OBJECT_POSITION_HPP

#include <rclcpp/rclcpp.hpp>

#include <opencv2/highgui.hpp>
#include <cv_bridge/cv_bridge.hpp>

#include <image_transport/subscriber_filter.hpp>

#include "message_filters/subscriber.h"
#include "message_filters/sync_policies/approximate_time.h"

#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "chessaton_interfaces/srv/box_positions.hpp"

namespace Chessaton {

class FindObjectPosition : public rclcpp::Node {
    public:
        FindObjectPosition();
        ~FindObjectPosition();
        void initialize();

        bool get_positions(
            std::shared_ptr<chessaton_interfaces::srv::BoxPositions::Request>  req,
            std::shared_ptr<chessaton_interfaces::srv::BoxPositions::Response> res);

    private:
        // Default topic names
        static constexpr char DEFAULT_IMAGE_TOPIC[] = "my_camera/image";
        static constexpr char DEFAULT_CLOUD_TOPIC[] = "my_camera/points";
    
        // topic names
        std::string image_topic_;
        std::string cloud_topic_;

        void synchronized_callback(
            const sensor_msgs::msg::Image::ConstSharedPtr& image,
            const sensor_msgs::msg::PointCloud2::ConstSharedPtr& pCloud);

        // Subscribers
        std::unique_ptr<image_transport::ImageTransport> it_;
        image_transport::SubscriberFilter image_sub_;
        std::unique_ptr<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>> cloud_sub_;

        // Synchronizer
        typedef message_filters::sync_policies::ApproximateTime<
            sensor_msgs::msg::Image, 
            sensor_msgs::msg::PointCloud2
        > SyncPolicy;
        
        // typedef message_filters::Synchronizer<SyncPolicy> Synchronizer;
        // std::shared_ptr<Synchronizer> sync_;
        std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
        rclcpp::Service<chessaton_interfaces::srv::BoxPositions>::SharedPtr service_;

        std::unique_ptr<tf2_ros::Buffer> tf_buffer;
        std::shared_ptr<tf2_ros::TransformListener> tf_listner;

        geometry_msgs::msg::Point box_position_base_frame_;
        geometry_msgs::msg::Point target_position_base_frame_;
        std::mutex mutex_;

        void show_image(std::string windowName, cv::Mat image);
        geometry_msgs::msg::Point transform_between_frames(geometry_msgs::msg::Point p, const std::string from_frame, const std::string to_frame);
        geometry_msgs::msg::Point pixel_to_3d_point(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& pCloud, const int u, const int v);
        std::vector<cv::Point2f> extract_centroids(cv::Mat canny_output);
        cv::Mat find_objects(cv::Mat cameraImage);
};

}
#endif