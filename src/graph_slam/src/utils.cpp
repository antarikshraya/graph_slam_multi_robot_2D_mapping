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

void graph_slam::utils::print_ICP_Result(const graph_slam::icp::ICPResult& result, const int precision) {
    std::cout << "\nResult after " << result.iterations << " iterations:\n\n";
    std::cout << "Error: " << result.error << "\n\nRotation Matrix:\n";
    print_eigen(result.R);
    std::cout << "Translation Vector:\n";
    print_eigen(result.t);
}