#include <iostream>

#include "graph_slam/icp.hpp"

using namespace graph_slam::icp;

// void ICP::init(std::shared_ptr<std::vector<Point2D>> start_cloud)
// {
//     prev_cloud_ = start_cloud;
//     std::cout << "Initatised";
//     // RCLCPP_INFO(this->get_logger(),
//     //             "Initialized ICP with first scan");
// }

void ICP::remove_outliers() {};
std::vector<int> ICP::find_correspondences() {};
void ICP::estimate_transform() {};
void ICP::update_map() {};

ICP::ICP() {
    this->max_iterations = 50;
};

ICP::ICP(
    const std::shared_ptr<std::vector<Eigen::Vector2d>> cloud, const int max_iterations = 50) {
    this->max_iterations = max_iterations;
    this->cloud = *cloud;
};

ICPResult ICP::register_scan(const std::shared_ptr<std::vector<Eigen::Vector2d>> scan) {};

int main () {
    graph_slam::icp::ICP icp;
}