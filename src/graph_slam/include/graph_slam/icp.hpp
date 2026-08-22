#pragma once

#include <vector>
#include <memory>

// #include "rclcpp/rclcpp.hpp"
#include <Eigen/Core>
#include <Eigen/Dense>

namespace graph_slam::icp {

    /* ICP Result which provides estimated Rigid Transform (`R` and `t`), current `error`, and number of `iterations`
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

    /* ICP class which provides modular scan alignment. Just initialise with constructor and initial scan
    and call `register_scan` whenever a new scan is available. The class handles data association, outlier
    removal, transform estimation, and scan transform. Upon presenting a new scan, the previous is moved to
    the reference, allowing incremental and iterative scan matching. */
    class ICP {
        private:
            /* Private Data */

            std::vector<Eigen::Vector2d> reference_scan;                // scan for reference

            std::vector<Eigen::Vector2d> current_scan;                  // current scan (query)

            int max_iterations = 50;                                    // maximum iterations for scan alignment

            std::vector<int> correspondences;                           // index of correspondences

            ICPResult _result;                                          // stores result of ICP each time `register_scan` finishes iteration

            double _error_threshold = 1e-8;                             // keeps scan matching until error shrinks below threshold 

            /* Private Methods */

            /**
             * Pre-processes scan to filter outliers
            **/
            void remove_outliers();

            /**
            * Generates correspondences based on nearest neighbour criterion to provide indices of matched points
            **/
            void determine_correspondences();
            
           /**
            * Estimates rotation and translation to transform and align scan with reference scan
            * @returns incremental `ICPResult` of current iteration 
           **/
            ICPResult estimate_transform();
            
            /**
             * transforms current scan with estimated R and t
             * @param result `ICPResult` of current iteration 
            **/
            void transform_scan(const ICPResult& result);

            /**
            * Computes the centroid of a scan of points
            * @param scan any scan to compute centroid
            * @returns `centroid` geometric centre of the scan
            **/
            Eigen::Vector2d compute_centroid(const std::vector<Eigen::Vector2d>& scan);

            /**
             * Updates stored accumulated result with incremental result
             * @param result `ICPResult` of current iteration 
            **/
            void update_result(const ICPResult& result);

            /**
             * Updates Reference and Query scans using provided scan
             * @param scan current scan
            **/
            void update_scans(const std::vector<Eigen::Vector2d>& scan);

        public:

            /**
             * Default Constructor - can be called to instantiate when no scan is available
             * default config:
             * `max_iterations`: 50, `_error_threshold`: 1e-8
            **/
            explicit ICP();

            /**
             * Parametric Constructor saves provided scan as reference
             * @param scan current scan
             * @param max_iterations maximum iterations to run ICP
            **/
            explicit ICP(
                const std::shared_ptr<std::vector<Eigen::Vector2d>> scan, const int max_iterations, const double error_threshold = 1e-8
            );


            /* Public Methods */

            /**
             * Receives a new scan, estimates transformation
             * @param scan current scan
             * @returns `ICPResult` total `R`, `t`, and `error` after ICP `iterations`
            **/
            ICPResult register_scan(const std::vector<Eigen::Vector2d> &scan);

            /**
             * Manually set a scan (useful if ICP instantiated without reference)
             * @param scan current scan
            **/
            void set_reference_scan(const std::vector<Eigen::Vector2d>& scan);
    };
};