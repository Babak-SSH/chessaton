#include "action_handler.hpp"
#include "position.hpp"
#include <sys/types.h>


int main(int argc, char * argv[]) {
    // Initialize ROS and create the Node
    rclcpp::init(argc, argv);
    auto const node = std::make_shared<rclcpp::Node>(
      "chess_demo",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
    );
    // we use sim_time for simulation in gazebo
    rclcpp::Parameter sim_time_param("use_sim_time", true);
    node->set_parameter(sim_time_param);

    // We spin up a SingleThreadedExecutor for the current state monitor to get information about the robot's state.
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread([&executor]() { executor.spin(); }).detach();

    Chessaton::ActionHandler robot_mp(node);

    geometry_msgs::msg::Pose grasp_pose;
    geometry_msgs::msg::Pose approach_grasp_pose;
    geometry_msgs::msg::Pose lift_pose;

    geometry_msgs::msg::Pose goal_pose;
    geometry_msgs::msg::Pose approach_goal_pose;
    geometry_msgs::msg::Pose retreat_pose;

    geometry_msgs::msg::Quaternion gripperQ;
    gripperQ.x = 0;
    gripperQ.y = 0.707107;
    gripperQ.z = 0;
    gripperQ.w = 0.707107;
    geometry_msgs::msg::Quaternion gripper45;
    gripper45.x = 0;
    gripper45.y = 0.3826834;
    gripper45.z = 0;
    gripper45.w = 0.9238795;

    float graspZ = 0.175;
    float approachZ = 0.24;
    float approachX = 0.05;
    float liftZ = 0.24;
    float liftX = 0.05;
    float goalZ = 0.18;
    float retreatZ = 0.24;
    float retreatX = 0.05;
    float graspWidth = 0.0034;
    float handOpen = 0.02;

    int start = a8;
    int end = h8;

    for(int i=start; i < end; i++) {
        grasp_pose.orientation = gripper45;
        std::tie(grasp_pose.position.x, grasp_pose.position.y) = SqToPos[i];
        grasp_pose.position.z = graspZ;

        approach_grasp_pose = grasp_pose;
        approach_grasp_pose.position.z = approachZ;
        approach_grasp_pose.position.x -= approachX;

        lift_pose  = grasp_pose;
        lift_pose.position.z = liftZ;
        lift_pose.position.x -= liftX;
        lift_pose.orientation = gripper45;

        goal_pose.orientation = gripper45;
        std::tie(goal_pose.position.x, goal_pose.position.y) = SqToPos[i+1];
        goal_pose.position.z = goalZ;

        approach_goal_pose = goal_pose;
        approach_goal_pose.position.z = approachZ;
        approach_goal_pose.position.x -= approachX;

        retreat_pose = goal_pose;
        retreat_pose.position.z = retreatZ;
        retreat_pose.position.x -= retreatX;
        retreat_pose.orientation = gripper45;

        RCLCPP_INFO(Chessaton::logger, "\n-------------------------------------\nMoving piece: %s -> %s\n-------------------------------------", IdxToStr[i].c_str(), IdxToStr[i+1].c_str());

        // open gripper
        RCLCPP_INFO(Chessaton::logger, "\n-------------------------------------\nOpening Gripper.\n-------------------------------------");
        robot_mp.move_gripper(handOpen);
        sleep(0.5);

        // approach to chess piece 
        RCLCPP_INFO(Chessaton::logger, "\n-------------------------------------\nApproaching the piece.\n-------------------------------------");
        robot_mp.move_to(approach_grasp_pose);
        sleep(0.5);

        // move tcp to chess piece
        RCLCPP_INFO(Chessaton::logger, "\n-------------------------------------\nGrasping position.\n-------------------------------------");
        robot_mp.move_to(grasp_pose);
        sleep(0.5);

        // grasp the chess piece
        RCLCPP_INFO(Chessaton::logger, "\n-------------------------------------\nGrasping the piece.\n-------------------------------------");
        robot_mp.move_gripper(graspWidth);
        sleep(0.5);

        // lift the chess piece 
        RCLCPP_INFO(Chessaton::logger, "\n-------------------------------------\nLifting the piece.\n-------------------------------------");
        robot_mp.move_to(lift_pose);
        sleep(0.5);

        // go to goal position  
        RCLCPP_INFO(Chessaton::logger, "\n-------------------------------------\nApproaching the destination.\n-------------------------------------");
        robot_mp.move_to(approach_goal_pose);
        sleep(0.5);

        // put down the piece
        RCLCPP_INFO(Chessaton::logger, "\n-------------------------------------\nPuting down the piece.\n-------------------------------------");
        robot_mp.move_to(goal_pose);
        sleep(0.5);
   
        // open the gripper to release the chess piece
        RCLCPP_INFO(Chessaton::logger, "\n-------------------------------------\nReleasing the piece.\n-------------------------------------");
        robot_mp.move_gripper(handOpen);
        sleep(0.5);

        // retreat from goal pose
        RCLCPP_INFO(Chessaton::logger, "\n-------------------------------------\nRetreating from the table.\n-------------------------------------");
        robot_mp.move_to(retreat_pose);
        sleep(0.5);
    }

    // got to home position
    RCLCPP_INFO(Chessaton::logger, "\n-------------------------------------\nGoing back to zero(home) position.\n-------------------------------------");
    robot_mp.home();

    RCLCPP_INFO(Chessaton::logger, "\n-------------------------------------\nEnd of the task.\n-------------------------------------");
    robot_mp.clear_visuals();
    executor.remove_node(node); 

    // Shutdown ROS
    rclcpp::shutdown();
    return 0;
}