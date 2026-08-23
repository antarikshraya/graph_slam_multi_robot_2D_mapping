#include <iostream>
#include <memory>
#include <cmath>
#include <algorithm>
#include <numeric>

#include "graph_slam/icp.hpp"
#include "Eigen/Dense"

/*
    TODO Pt2Plane ICP
    TODO Plane2Plane ICP
    TODO Robust LS ICP
*/

/**
 * print eigen vector like numpy arrays
**/
void print_eigen(const Eigen::Vector2d& vec) {
    std::cout << "[" << vec.x() << "," << vec.y() << "]\n";
}

/**
 * print eigen matrix like numpy arrays
**/
void print_eigen(const Eigen::Matrix2d& mat) {
    std::cout << "["
              << mat(0, 0) << " " << mat(0, 1) << "]\n["
              << mat(1, 0) << " " << mat(1, 1)
              << "]\n";
}

/**
 * print scans (vector of points) like numpy arrays
**/
void print_scan(const std::vector<Eigen::Vector2d>& scan) {
    for (const Eigen::Vector2d &point : scan)
    {
        print_eigen(point);
    }
}

int main() {
    std::cout << "Testing ICP modes\n\n";

    /*
        ICP Data Setup
    */

    // scan vector of 30 entries
    std::vector<Eigen::Vector2d> scan(30);
    for (size_t i = 0; i < scan.size(); i++)
    {
        scan[i] = {i, 0.2 * i * sin(0.5 * i)};
    }
    
    // std::cout << "original data:\n";
    // print_scan(scan);

    const double angle = M_PI / 4;
    Eigen::Matrix2d R_true;
    R_true << cos(angle), -sin(angle), sin(angle), cos(angle);

    std::cout << "Test Data transformed by the following:\n\nrotation matrix:\n";
    print_eigen(R_true);

    Eigen::Vector2d t_true;
    t_true << -2, 5;

    std::cout << "\ntranslation vector:\n";
    print_eigen(t_true);

    std::vector<Eigen::Vector2d> moved(30);

    std::transform(scan.cbegin(), scan.cend(), moved.begin(), 
        [&R_true, &t_true] (const Eigen::Vector2d& point) {
            return R_true * point + t_true;
        }
    );

    // std::cout << "moved data:\n";
    // print_scan(moved);
    
    /*
        Point to Point ICP Config
    */

    // std::shared_ptr<std::vector<Eigen::Vector2d>> scan_ptr = std::make_shared<std::vector<Eigen::Vector2d>> (scan);

    const int max_iters = 50;
    const double error_threshold = 1e-8;
    graph_slam::icp::Pt2Pt mode;
    graph_slam::icp::ICP icp_object(mode, max_iters, error_threshold);

    std::cout << "\n1. Point to Point ICP\n";
    icp_object.set_reference_scan(scan);
    const graph_slam::icp::ICPResult result = icp_object.register_scan(moved);

    std::cout << "\nResult after " << result.iterations << " iterations:\n" 
    << "Error: " << result.error << ", \n\nrotation matrix:\n";
    print_eigen(result.R);
    std::cout << "\ntranslation vector:\n";
    print_eigen(result.t);
    std::cout << "\n";

    return 0;
}