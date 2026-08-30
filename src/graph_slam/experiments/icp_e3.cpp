#include <iostream>
#include <memory>
#include <cmath>
#include <algorithm>
#include <numeric>
#include <random>

#include "graph_slam/icp.hpp"
#include "graph_slam/kernel.hpp"
#include "graph_slam/utils.hpp"
#include "Eigen/Dense"

using namespace graph_slam::icp;
using namespace graph_slam::utils;
using namespace graph_slam::kernel;

const bool VERBOSITY = false;

void run_pt2pt_ls_huber(
        const std::vector<Eigen::Vector2d>& scan, const std::vector<Eigen::Vector2d>& moved,
    const int max_iters, const double error_threshold, const double param
) {
    Pt2Pt_LS mode;
    Huber kernel;
    // set up Huber with new parameter
    kernel.set_param(param);
    mode.set_kernel(kernel);
    ICP icp(mode, max_iters, error_threshold);
    icp.set_verbose(VERBOSITY);

    icp.set_reference_scan(scan);
    ICPResult result = icp.register_scan(moved);

    std::cout << param << ";" << result.iterations << ";" << result.error << ";\n";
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

std::vector<Eigen::Vector2d> create_random_data(std::vector<Eigen::Vector2d>& scan) {
    // generate random angle and translation

    // const double max_angle = M_PI * 2;
    // const double min_angle = 0;
    // const double max_dist = 50;
    // const double min_dist = 0;

    // std::random_device rd;
    // std::mt19937 gen{rd()};
    // std::uniform_real_distribution<double> dist{min_dist, max_dist};
    // std::uniform_real_distribution<double> angle{min_angle, max_angle};

    // const double theta = angle(gen);
    // const double dist_x = dist(gen);
    // const double dist_y = dist(gen);

    const double theta = M_PI / 4;
    const double dist_x = -2;
    const double dist_y = 5;

    // create moved scan

    Eigen::Matrix2d R_true;
    R_true << cos(theta), -sin(theta), sin(theta), cos(theta);

    Eigen::Vector2d t_true;
    t_true << dist_x, dist_y;

    std::vector<Eigen::Vector2d> moved(30);

    std::transform(scan.cbegin(), scan.cend(), moved.begin(), 
        [&R_true, &t_true] (const Eigen::Vector2d& point) {
            return R_true * point + t_true;
        }
    );

    // compute expected result
    // compute_expected_result(R_true, t_true);

    // pass moved scan to ICP
    return moved;
}

int main() {
    std::cout << "Experiment 3: Parameter Tuning for Huber Kernel\n";
    std::cout << "===============================================\n";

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
        
    /*
        ICP Parameters
    */

    const int max_iters = 50;
    // setting reasonable threshold to accept convergence
    const double error_threshold = 1e-4;
    const size_t max_test_iters = 100;

    /*
        Parameters to test Huber Kernel
    */
    std::vector<int> params(max_test_iters);
    for (size_t i = 0; i < max_test_iters; i++)
    {
        params[i] = i;
    }
    
    /*
        Main Testing Loop
        1. Generate Random Data
        2. Run ICP Modes
    */

    for (size_t i = 0; i < max_test_iters; i++)
    {
        // std::cout << "Beginning Iteration " << i << " of Experiment 3\n";
        const std::vector<Eigen::Vector2d> moved = create_random_data(scan);

        /* Point to Point Least Squares ICP with Huber Kernel */
        run_pt2pt_ls_huber(scan, moved, max_iters, error_threshold, params[i]);
    }

    return 0;
}