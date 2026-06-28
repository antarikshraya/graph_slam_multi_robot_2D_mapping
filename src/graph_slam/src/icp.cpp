#include <iostream>
#include <algorithm>
#include <iterator>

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

std::vector<int> ICP::find_correspondences(const std::shared_ptr<std::vector<Eigen::Vector2d>> scan) {

    // reserves a vector the size of current scan
    std::vector<int> correspondences;
    correspondences.reserve(scan->size());

    // check through all points in the new scan for correspondences
    for (const Eigen::Vector2d& point: *scan) {
        double min_dist_sq = std::numeric_limits<double>::max();
        int idx = -1;

        // check through all points in the previous scan
        for (std::size_t i = 0; i < prev_scan->size(); i++) {
            // squared norm is enough to indicate magnitude of distance without sqrt operation
            double dist_sq = (point - prev_scan->at(i)).squaredNorm();

            // update min dist if better found
            if (dist_sq < min_dist_sq) {
                min_dist_sq = dist_sq;
                idx = static_cast<int>(i);
            }
        }

        correspondences.push_back(idx);
    }

    return correspondences;
};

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