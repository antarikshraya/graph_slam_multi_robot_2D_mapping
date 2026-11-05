#include "graph_slam/utils.hpp"
#include <iomanip>


void graph_slam::utils::print_eigen(const Eigen::MatrixXd& mat, const int precision) {
    const int num_rows = mat.rows();
    const int num_cols = mat.cols();

    // precision formatting 
    std::cout << std::setprecision(precision);
    // right justified
    std::cout << std::right;

    for (size_t i = 0; i < num_rows; i++)
    {
        std::cout << "[";

        for (size_t j = 0; j < num_cols; j++)
        {
            std::cout << std::setw(6) << mat(i, j);
            if (j != num_cols - 1)
            {
                std::cout << ", ";
            }
        }
        std::cout << "]\n";
    }
    std::cout << "\n";
}

void graph_slam::utils::print_scan(const std::vector<Eigen::Vector2d>& scan, const int precision) {
    for (const Eigen::Vector2d &point : scan)
    {
        graph_slam::utils::print_eigen(point, precision);
    }
}

void graph_slam::utils::print_err(const double error, const int precision) {
    std::cout << std::setprecision(precision);
    std::cout << "error: " << error << "\n";
};

void graph_slam::utils::print_iter(const int iter, const int precision) {
    std::cout << std::setprecision(precision);
    std::cout << "iterations: " << iter << "\n";
}

void graph_slam::utils::print_rot(const Eigen::Matrix2d& rot, const int precision) {
    std::cout << "rotation matrix:\n";
    print_eigen(rot, precision);
}

void graph_slam::utils::print_trans(const Eigen::Vector2d& trans, const int precision) {
    std::cout << "translation vector:\n";
    print_eigen(trans, precision);
}

void graph_slam::utils::print_ICP_Result(const graph_slam::icp::ICPResult& result, const int precision) {
    std::cout << "========result:========\n";
    print_iter(result.iterations, precision);
    print_err(result.error, precision);
    print_rot(result.R, precision);
    print_trans(result.t, precision);
}