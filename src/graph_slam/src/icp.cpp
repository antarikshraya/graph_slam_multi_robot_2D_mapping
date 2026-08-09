#include <iostream>
#include <algorithm>
#include <iterator>

#include "graph_slam/icp.hpp"

/*
TODO abstract ICP class with abstracted CorrespondenceFinder and Loss classes
TODO plane 2 plane ICP
TODO outlier removal
TODO robust kernel weighting
TODO documentation
*/

using namespace graph_slam::icp;

// void ICP::init(std::shared_ptr<std::vector<Point2D>> start_cloud)
// {
//     prev_cloud_ = start_cloud;
//     std::cout << "Initatised";
//     // RCLCPP_INFO(this->get_logger(),
//     //             "Initialized ICP with first scan");
// }

void ICP::remove_outliers() {
    // TODO implement outlier removal
};

std::vector<int> ICP::determine_correspondences(const std::vector<Eigen::Vector2d> &scan) {

    // reserves a vector the size of current scan
    correspondences.reserve(scan.size());

    // check through all points in the new scan for correspondences
    for (const Eigen::Vector2d& point: scan) {
        // FIXME: use first instead of max of doubles
        double min_dist_sq = std::numeric_limits<double>::max();
        int idx = -1;

        // check through all points in the previous scan
        for (std::size_t i = 0; i < this->prev_scan.size(); i++) {
            // squared norm is enough to indicate magnitude of distance without sqrt operation
            // small gainz are actually big gainz
            double dist_sq = (point - this->prev_scan.at(i)).squaredNorm();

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

void ICP::estimate_transform(const std::vector<Eigen::Vector2d>& scan) {
    // Centroids

    Eigen::Vector2d y_centroid = compute_centroid(this->prev_scan);
    Eigen::Vector2d x_centroid = compute_centroid(scan);

    // Covariance
    Eigen::Matrix2d H = Eigen::Matrix2d::Zero();
    for (size_t i = 0; i < scan.size(); ++i) {
        const Eigen::Vector2d x = scan[i] - x_centroid;
        const Eigen::Vector2d y = (this->prev_scan)[i] - y_centroid;

        H += x * y.transpose();
    }

    // SVD(H) = U * D * V.t
    const Eigen::JacobiSVD<Eigen::Matrix2d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const Eigen::Matrix2d U = svd.matrixU();
    const Eigen::Matrix2d V = svd.matrixV();

    // Rotation: V * U.t
    const Eigen::Matrix2d R = V * U.transpose();

    // Translation: y0 - R * x0
    const Eigen::Vector2d t = y_centroid - R * x_centroid;

    // Error update
    double error = 0.0;

    for (size_t i = 0; i < scan.size(); ++i) {
        Eigen::Vector2d transformed = R * scan[i] + t;
        error += (transformed - (this->prev_scan)[i]).squaredNorm();
    }
    error = std::sqrt(error / scan.size());

    // new rotation
    this->_result.R = R;
    // new translation
    this->_result.t = t;
    // update error
    this->_result.error = error;
    // increment iterations
    this->_result.iterations++;
};

Eigen::Vector2d ICP::compute_centroid(const std::vector<Eigen::Vector2d>& cloud) {
    Eigen::Vector2d sum = Eigen::Vector2d::Zero();

    const size_t size = cloud.size();

    for (const Eigen::Vector2d& point: cloud) {
        sum += point;
    }

    const Eigen::Vector2d centroid = sum / size;
    
    return centroid;
}

void ICP::transform_scan(const std::vector<Eigen::Vector2d>& scan) {
    this->prev_scan.clear();
    this->prev_scan.reserve(scan.size());

    for (const Eigen::Vector2d& point : scan) {
        this->prev_scan.push_back(_result.R * point + _result.t);
    }
};

ICP::ICP() {
    this->max_iterations = 50;
};

ICP::ICP(
    const std::shared_ptr<std::vector<Eigen::Vector2d>> cloud, const int max_iterations) {
    this->max_iterations = max_iterations;
    this->cloud = *cloud;
    this->prev_scan = *cloud;
};

ICPResult ICP::register_scan(const std::vector<Eigen::Vector2d> &scan) {

    Eigen::Matrix3d T_total = Eigen::Matrix3d::Identity();
    
    // while (e has decreased and e > threshold)
    while (this->_result.error > this->_error_threshold)
    {
        // determine correspondences
        determine_correspondences(scan);

        // compute transformation params
        estimate_transform(scan);

        Eigen::Matrix3d T_inc = Eigen::Matrix3d::Identity();
        T_inc.block<2, 2>(0, 0) = this->_result.R;
        T_inc.block<2, 1>(0, 2) = this->_result.t;

        T_total = T_inc * T_total;

        // transform scan
        transform_scan(scan);
    }

    this->_result.R = T_total.block<2, 2>(0, 0);
    this->_result.t = T_total.block<2, 1>(0, 2);
    
    return this->_result;
};