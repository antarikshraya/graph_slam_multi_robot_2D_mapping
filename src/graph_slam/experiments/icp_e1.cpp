#include <iostream>
#include <memory>
#include <cmath>
#include <algorithm>
#include <numeric>

#include "graph_slam/icp.hpp"
#include "graph_slam/kernel.hpp"
#include "graph_slam/utils.hpp"
#include "Eigen/Dense"

using namespace graph_slam::icp;
using namespace graph_slam::utils;
using namespace graph_slam::kernel;

void run_pt2pt(
    const std::vector<Eigen::Vector2d>& scan, const std::vector<Eigen::Vector2d>& moved,
    const int max_iters, const double error_threshold
) {
    Pt2Pt mode;
    ICP icp(mode, max_iters, error_threshold);
    icp.set_verbose(true);

    std::cout << "1. Point to Point ICP\n";
    icp.set_reference_scan(scan);
    ICPResult result = icp.register_scan(moved);

    print_ICP_Result(result);
};

void run_pt2pt_ls(
    const std::vector<Eigen::Vector2d>& scan, const std::vector<Eigen::Vector2d>& moved,
    const int max_iters, const double error_threshold
) {
    Pt2Pt_LS mode;
    ICP icp(mode, max_iters, error_threshold);
    icp.set_verbose(true);

    std::cout << "2. Point to Point Least Squares ICP\n";
    icp.set_reference_scan(scan);
    ICPResult result = icp.register_scan(moved);

    print_ICP_Result(result);
}

void run_pt2plane(
    const std::vector<Eigen::Vector2d>& scan, const std::vector<Eigen::Vector2d>& moved,
    const int max_iters, const double error_threshold
) {
    Pt2Plane mode;
    ICP icp(mode, max_iters, error_threshold);
    icp.set_verbose(true);

    std::cout << "3. Point to Plane Least Squares ICP\n";
    icp.set_reference_scan(scan);
    ICPResult result = icp.register_scan(moved);

    print_ICP_Result(result);
}

void run_pt2pt_ls_huber(
        const std::vector<Eigen::Vector2d>& scan, const std::vector<Eigen::Vector2d>& moved,
    const int max_iters, const double error_threshold
) {
    Pt2Pt_LS mode;
    Huber kernel;
    kernel.set_param(10);
    mode.set_kernel(kernel);
    ICP icp(mode, max_iters, error_threshold);
    icp.set_verbose(true);

    std::cout << "4. Point to Point Least Squares ICP with Huber Kernel\n";
    icp.set_reference_scan(scan);
    ICPResult result = icp.register_scan(moved);

    print_ICP_Result(result);
}

void compute_expected_result(const Eigen::Matrix2d& R, const Eigen::Vector2d& t) {
    // x' = Rx + t
    // x = R^-1 * (x' - t)

    const Eigen::Matrix2d R_ = R.transpose();
    const Eigen::Vector2d t_ = - R_ * t;
    std::cout << "expected rotation matrix:\n";
    print_eigen(R_);
    std::cout << "expected translation vector:\n";
    print_eigen(t_);
}

int main() {
    std::cout << "Experiment 1: ICP Modes and convergence rates.\n\n";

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

    compute_expected_result(R_true, t_true);

    // std::cout << "moved data:\n";
    // print_scan(moved);
    
    /*
        ICP Parameters (constant across all modes)
    */

    const int max_iters = 50;
    // setting super small threshold to ensure ICP does not stop early 
    const double error_threshold = 1e-20;

    /*
        Point to Point SVD ICP
    */
    run_pt2pt(scan, moved, max_iters, error_threshold);

    /*
        Point to Point Least Squares ICP
    */
    run_pt2pt_ls(scan, moved, max_iters, error_threshold);

    /*
        Point to Plane Least Squares ICP
    */
    run_pt2plane(scan, moved, max_iters, error_threshold);

    /*
        Point to Point Least Squares ICP with Huber Kernel
    */
    run_pt2pt_ls_huber(scan, moved, max_iters, error_threshold);

    return 0;
}