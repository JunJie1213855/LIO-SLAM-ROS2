#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "freedom/freenode.h"

using namespace freedom;
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto freenode = std::make_shared<FreeNode>();
    std::cout << "FreeDOM!!!" << std::endl;
    rclcpp::spin(freenode);
    rclcpp::shutdown();

    return 0;
}
