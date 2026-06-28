#pragma once

#include <vector>
#include <memory>

// #include "rclcpp/rclcpp.hpp"
#include <Eigen/Core>
#include <Eigen/Dense>

namespace graph_slam::icp {

    /* ICP class which provides modular scan alignment. Just Initialise with constructor and call
    register scan whenever a new scan is available. The class handles data association, outlier
    removal, transform estimation, and map update. */
    class ICP {
        private:
            /* Private Data */

            std::vector<Eigen::Vector2d> cloud;                         // internal point cloud

            std::shared_ptr<std::vector<Eigen::Vector2d>> prev_scan;    // previous scan

            int max_iterations = 50;                                    // maximum iterations for scan alignment

            /* Private Methods */

            // Pre-processes scan to filter outliers
            void remove_outliers();

            // Generates correspondences based on nearest neighbour criterion to provide indices of
            // matched points
            std::vector<int> find_correspondences(const std::shared_ptr<std::vector<Eigen::Vector2d>> scan);
            
            // Computes Rotation and Translation to transform and align Scan with current Cloud
            void estimate_transform();
            
            // Updates local Cloud to incorporate Transformed Scan
            void update_map();
            
        public:
            /* Constructors and Destructors */

            // Generates an empty cloud
            explicit ICP();

            // Saves provided cloud as local Cloud
            explicit ICP(
                const std::shared_ptr<std::vector<Eigen::Vector2d>> cloud, const int max_iterations = 50
            );

            // Default destructor
            ~ICP() = default;

            /* Public Methods */
            ICPResult register_scan(const std::shared_ptr<std::vector<Eigen::Vector2d>> scan);
    };

    /* ICP Result which provides estimated Rigid Transform, current Error, and number of iterations
    run */
    struct ICPResult {
        Eigen::Matrix2d R;  // Estimated Rotation
        Eigen::Vector2d t;  // Estimated Translation
        double error;       // Current Error
        int iterations;     // Iterations run
    };

};

// namespace graph_slam::icp
// {
//     struct Point2D
//     {
//         double x{0.0};
//         double y{0.0};
//     };
//     struct Transform2D
//     {
//         double x{0.0};
//         double y{0.0};
//         double theta{0.0};
//     };

//     class Icp
//     {
//     public:
//         explicit Icp();
//         void init(std::shared_ptr<std::vector<Point2D>> first_cloud);

//     private:
//         std::shared_ptr<std::vector<Point2D>> prev_cloud_;
//         // rclcpp::Logger logger_;
//     };
// }
