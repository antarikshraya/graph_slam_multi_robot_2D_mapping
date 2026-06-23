#include <iostream>

#include "graph_slam/icp.hpp"

using namespace graph_slam::icp;

Icp::Icp() {
    //
};

void Icp::init(std::shared_ptr<std::vector<Point2D>> start_cloud)
{
    prev_cloud_ = start_cloud;
    std::cout << "Initatised";
    // RCLCPP_INFO(this->get_logger(),
    //             "Initialized ICP with first scan");
}