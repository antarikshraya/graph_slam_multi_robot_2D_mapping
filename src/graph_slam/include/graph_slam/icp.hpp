#pragma once

#include <vector>
#include <memory>

// #include "rclcpp/rclcpp.hpp"
// #include <Eigen/Core>
// #include <Eigen/Dense>

namespace graph_slam::icp
{
    struct Point2D
    {
        double x{0.0};
        double y{0.0};
    };
    struct Transform2D
    {
        double x{0.0};
        double y{0.0};
        double theta{0.0};
    };

    class Icp
    {
    public:
        explicit Icp();
        void init(std::shared_ptr<std::vector<Point2D>> first_cloud);

    private:
        std::shared_ptr<std::vector<Point2D>> prev_cloud_;
        // rclcpp::Logger logger_;
    };
}
