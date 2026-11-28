#include "ltslam/LTslam.h"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("ltslam");
    int result = 0;
    try {
        LTslam processor(node);
        RCLCPP_INFO(node->get_logger(), "Processing started");
        processor.run();
        RCLCPP_INFO(node->get_logger(), "Processing complete");
        // Keep visualization publishers available until Ctrl-C.
        rclcpp::spin(node);
    } catch (const std::exception & error) {
        RCLCPP_ERROR(node->get_logger(), "%s", error.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}
