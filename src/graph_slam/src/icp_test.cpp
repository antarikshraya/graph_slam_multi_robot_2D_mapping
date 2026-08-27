#include <iostream>
#include <memory>
#include <cmath>
#include <algorithm>
#include <numeric>

#include "graph_slam/icp.hpp"
#include "graph_slam/utils.hpp"
#include "graph_slam/kernel.hpp"
#include "Eigen/Dense"

using namespace graph_slam::utils;

/*
    TODO Plane2Plane ICP
*/

int main() {
    std::cout << "Testing ICP modes\n\n";

    /*
        ICP Data Setup
    */

    // scan vector of 30 entries
    // using the same data from Igor B.'s notebook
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

    std::cout << "Test Data transformed by the following:\n\nRotation Matrix:\n";
    print_eigen(R_true);

    Eigen::Vector2d t_true;
    t_true << -2, 5;

    std::cout << "Translation Vector:\n";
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
        Point to Point SVD ICP
    */

    const int max_iters = 50;
    const double error_threshold = 1e-8;
    graph_slam::icp::Pt2Pt pt2pt_mode;
    graph_slam::icp::ICP pt2pt_icp(pt2pt_mode, max_iters, error_threshold);

    std::cout << "1. Point to Point ICP\n";
    pt2pt_icp.set_reference_scan(scan);
    graph_slam::icp::ICPResult pt2pt_result = pt2pt_icp.register_scan(moved);

    graph_slam::utils::print_ICP_Result(pt2pt_result);

    /*
        Point to Point Least Squares ICP
    */

    graph_slam::icp::Pt2Pt_LS pt2pt_ls_mode;
    graph_slam::icp::ICP pt2pt_ls_icp(pt2pt_ls_mode, max_iters, error_threshold);

    std::cout << "2. Point to Point Least Squares ICP\n";
    pt2pt_ls_icp.set_reference_scan(scan);
    graph_slam::icp::ICPResult pt2pt_ls_result = pt2pt_ls_icp.register_scan(moved);

    graph_slam::utils::print_ICP_Result(pt2pt_ls_result);

    /*
        Point to Point Least Squares ICP with Huber Loss
    */

    graph_slam::icp::Pt2Pt_LS pt2pt_ls_mode_huber;
    graph_slam::kernel::Kernel Huber;
    Huber.set_param(10);
    pt2pt_ls_mode_huber.set_kernel(Huber);
    graph_slam::icp::ICP pt2pt_ls_huber_icp(pt2pt_ls_mode_huber, max_iters, error_threshold);

    std::cout << "3. Point to Point Least Squares with Huber Loss ICP\n";
    pt2pt_ls_huber_icp.set_reference_scan(scan);
    graph_slam::icp::ICPResult pt2pt_ls_huber_result = pt2pt_ls_huber_icp.register_scan(moved);

    graph_slam::utils::print_ICP_Result(pt2pt_ls_huber_result);

    /*
        Point to Plane Least Squares ICP
    */

    graph_slam::icp::Pt2Plane pt2plane_mode;
    graph_slam::icp::ICP pt2plane_icp(pt2plane_mode, max_iters, error_threshold);

    std::cout << "4. Point to Plane Least Squares ICP\n";
    pt2plane_icp.set_reference_scan(scan);
    graph_slam::icp::ICPResult pt2plane_result = pt2plane_icp.register_scan(moved);

    graph_slam::utils::print_ICP_Result(pt2plane_result);

    return 0;
}