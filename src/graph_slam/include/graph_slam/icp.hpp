#pragma once

#include <vector>
#include <memory>

// #include "rclcpp/rclcpp.hpp"
#include <Eigen/Core>
#include <Eigen/Dense>

namespace graph_slam::icp {

    /* ICP Result which provides estimated Rigid Transform, current Error, and number of iterations
    run */
    struct ICPResult {
        // Estimated Rotation (instantiated as identity)
        Eigen::Matrix2d R = Eigen::Matrix2d::Identity();
        // Estimated Translation (instantiated as zero)
        Eigen::Vector2d t = Eigen::Vector2d::Zero();  
        // Current Error (instantiated as infinity)
        double error = std::numeric_limits<double>::max();
        // Iterations run (instantiated as zero) 
        int iterations = 0;     
    };

    /* ICP class which provides modular scan alignment. Just Initialise with constructor and call
    register scan whenever a new scan is available. The class handles data association, outlier
    removal, transform estimation, and map update. */
    class ICP {
        private:
            /* Private Data */

            std::vector<Eigen::Vector2d> cloud;                         // internal point cloud

            std::vector<Eigen::Vector2d> prev_scan;                     // previous scan

            int max_iterations = 50;                                    // maximum iterations for scan alignment

            std::vector<int> correspondences;                           // index correspondences

            ICPResult _result;                                          // stores result of each iteration of ICP

            double _error_threshold;                                    // keeps scan matching until error shrinks below threshold 

            /* Private Methods */

            /**
             * Pre-processes scan to filter outliers
            **/
            void remove_outliers();

            /**
            * Generates correspondences based on nearest neighbour criterion to provide indices of matched points
            * @param scan current scan
            **/
            std::vector<int> determine_correspondences(const std::vector<Eigen::Vector2d> &scan);
            
           /**
            * Estimates rotation and translation to transform and align scan with current cloud.
            * @param scan current scan
           **/
            void estimate_transform(const std::vector<Eigen::Vector2d> &scan);
            
            /**
             * transforms passed scan to update local cloud
             * @param scan current scan
            **/
            void transform_scan(const std::vector<Eigen::Vector2d>& scan);

            /**
            * Computes the centroid of a point cloud
            * @param cloud point cloud
            **/
            Eigen::Vector2d compute_centroid(const std::vector<Eigen::Vector2d> &cloud);

            
        public:
            /* Constructors and Destructors */

            /**
             * Default Constructor
             * Generates an empty cloud
            **/
            explicit ICP();

            /**
             * Parametric Constructor saves provided cloud as local Cloud
             * @param cloud point cloud
             * @param max_iterations maximum iterations to run ICP
            **/
            explicit ICP(
                const std::shared_ptr<std::vector<Eigen::Vector2d>> cloud, const int max_iterations = 50
            );

            /* Public Methods */

            /**
             * Receives a new scan, estimates transformation, incorporates into existing cloud
             * @param scan current scan
            **/
            ICPResult register_scan(const std::vector<Eigen::Vector2d> &scan);
    };
};