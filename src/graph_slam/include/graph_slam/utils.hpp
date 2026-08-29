#include <iostream>
#include <vector>

#include "Eigen/Dense"
#include "graph_slam/icp.hpp"

/**
 * utility functions to make our lives a bit easier
**/
namespace graph_slam:: utils {
    /**
     * print eigen matrices like numpy arrays
     * @param mat matrix containing vectors
     * @param precision number of digits after decimal point; default `2`
    **/
    void print_eigen(const Eigen::MatrixXd& mat, const int precision = 2);

    /**
     * print scans (vector of points) like numpy arrays
     * @param scan vector containing points
     * @param precision number of digits after decimal point; default `2`
    **/
    void print_scan(const std::vector<Eigen::Vector2d>& scan, const int precision = 2);

    /**
     * print formatted error for ICP
     * @param error produced from ICP iteration
     * @param precision number of digits after decimal point; default `2`
    **/
    void print_err(const double error, const int precision = 2);

    /**
     * print formatted iterations for ICP
     * @param iter produced from ICP iteration
     * @param precision number of digits after decimal point; default `2`
    **/
    void print_iter(const int iter, const int precision = 2);

    /**
     * print formatted rotation matrix for ICP
     * @param rot produced from ICP iteration
     * @param precision number of digits after decimal point; default `2`
    **/
    void print_rot(const Eigen::Matrix2d& rot, const int precision = 2);

    /**
     * print formatted translation vector for ICP
     * @param trans produced from ICP iteration
     * @param precision number of digits after decimal point; default `2`
    **/
    void print_trans(const Eigen::Vector2d& trans, const int precision = 2);

    /**
     * print formatted result for ICP
     * @param result produced from ICP iteration
     * @param precision number of digits after decimal point; default `2`
    **/
    void print_ICP_Result(const graph_slam::icp::ICPResult& result, const int precision = 2);
}