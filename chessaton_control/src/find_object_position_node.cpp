#include "../include/find_object_position.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<Chessaton::FindObjectPosition>();
    node->initialize();
    
    rclcpp::spin(node);
    rclcpp::shutdown();
    
    return 0;
}