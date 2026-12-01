#include "removert/Removerter.h"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("removert");
    int result = 0;
    try {
        const bool exit_after_save = node->declare_parameter<bool>("exit_after_save", false);
        ltremovert::Removerter processor(node);
        RCLCPP_INFO(node->get_logger(), "Processing started");
        processor.run();
        RCLCPP_INFO(node->get_logger(), "Processing complete");
        // Keep visualization publishers available until Ctrl-C.
        if (!exit_after_save)
            rclcpp::spin(node);
    } catch (const std::exception & error) {
        RCLCPP_ERROR(node->get_logger(), "%s", error.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}
