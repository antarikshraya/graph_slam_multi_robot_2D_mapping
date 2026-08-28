#pragma once

#include <vector>
#include <memory>

// #include "rclcpp/rclcpp.hpp"
#include <Eigen/Core>
#include <Eigen/Dense>
#include "graph_slam/kernel.hpp"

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

    /* Selectable Mode for ICP */
    class ICP_Mode {
        protected:
            std::vector<Eigen::Vector2d> _reference_scan;               // scan for reference

            std::vector<Eigen::Vector2d> _current_scan;                 // current scan (query)

            std::vector<Eigen::Vector2d> _last_raw_scan;                // previous raw (untransformed) scan, used as next reference

            std::vector<int> _correspondences;                          // index of correspondences

            size_t _num_curr_pts = 0;                                   // number of points in current scan (queryw)

            ICPResult _result;                                          // stores result of ICP each time `register_scan` finishes iteration

            graph_slam::kernel::Kernel _kernel;                         // kernel for error handling and outlier removal; default: `simple`
    
        public:

            /**
             * Virtual Destructor
            **/
            virtual ~ICP_Mode() = default;

            /**
             * Set desired Kernel/ Loss for ICP
             * @param kernel desired loss function; default: `step`
            **/
            void set_kernel(graph_slam::kernel::Kernel& kernel);

            /**
             * Estimates rotation and translation to transform and align scan with reference scan
             * @returns incremental `ICPResult` of current iteration 
            **/
            virtual ICPResult estimate_transform() = 0;

            /**
             * Determines correspondences based on the chosen `ICP_Mode`. Default: nearest neighbour
            **/
            virtual void determine_correspondences();

            /**
             * Sets provided scan as reference and current (only to be used once)
             * @param scan current scan
            **/
            void set_reference_scan(const std::vector<Eigen::Vector2d>& scan);

            /**
             * Updates Reference and Query scans using provided scan. Resets internal state and flags
             * @param scan current scan
            **/
            virtual void prepare_for_next_scan(const std::vector<Eigen::Vector2d>& scan);

            /**
             * Updates stored accumulated result with incremental result
             * @param result `ICPResult` of current iteration 
            **/
            void update_result(const ICPResult& result);

            /**
            * Computes the centroid of a scan of points
            * @param scan any scan to compute centroid
            * @returns `centroid` geometric centre of the scan
            **/
            Eigen::Vector2d compute_centroid(const std::vector<Eigen::Vector2d>& scan);

            /**
             * transforms current scan with estimated R and t
             * @param result `ICPResult` of current iteration 
            **/
            void transform_scan(const ICPResult& result);

            /**
             * Returns final result after ICP convergence criterion met
             * @returns final ICP result
            **/
            ICPResult result() const;

            /**
             * The derivative of a rotation matrix
             * @param angle in radian
             * @returns `dR`: [[-s, -c], [c, -s]]
            **/
            Eigen::Matrix2d dR_mat(const double angle);

            /**
             * Rotation matrix from an angle
             * @param angle in radian
             * @returns `R`: [[c, -s], [s, c]]
            **/
            Eigen::Matrix2d R_mat(const double angle);

            /**
             * 2x3 Jacobian for params `x, y, theta`
            **/
            Eigen::MatrixXd Jacobian(const Eigen::Vector2d& point);
    };

    /* Point to Point Correspondences with closed-form SVD solution */
    class Pt2Pt : public ICP_Mode {
        private:

        public:
            /**
             * Estimates rotation and translation to transform and align scan with reference scan using Pt2Pt correspondences
             * @returns incremental `ICPResult` of current iteration 
            **/
            ICPResult estimate_transform() override;
    };

    /* Point to Point Correspondences with Least Squares-based solution */
    class Pt2Pt_LS : public ICP_Mode {
        private:
            Eigen::Vector3d _params = Eigen::Vector3d::Zero();      // parameters to estimate: `[x, y, theta]`

            Eigen::Matrix2d _R = Eigen::Matrix2d::Zero();           // incremental rotation matrix            
            
            Eigen::Vector2d _t = Eigen::Vector2d::Zero();           // incremental translation vector

        public:
            /**
             * Estimates rotation and translation to transform and align scan with reference scan using Pt2Pt correspondences
             * @returns incremental `ICPResult` of current iteration 
            **/
            ICPResult estimate_transform() override;

            /**
             * Updates Reference and Query scans using provided scan. Resets internal state and flags
             * @param scan current scan
            **/
            void prepare_for_next_scan(const std::vector<Eigen::Vector2d>& scan) override;
        };

    /* Point to Plane Correspondences with Least Squares-based solution */
    class Pt2Plane : public ICP_Mode {
        private:
            std::vector<Eigen::Vector2d> _normals;                  // normals of `reference_scan` at each index

            bool _normals_computed = false;                         // flag to check if normals have been computed already

            Eigen::Vector3d _params = Eigen::Vector3d::Zero();      // parameters to estimate: `[x, y, theta]`

            Eigen::Matrix2d _R = Eigen::Matrix2d::Zero();           // incremental rotation matrix            
            
            Eigen::Vector2d _t = Eigen::Vector2d::Zero();           // incremental translation vector

            /**
             * computes normals for each point in the scan
            **/
            void compute_normals();

        public:
            /**
             * Estimates rotation and translation to transform and align scan with reference scan using Pt2Plane correspondences and normals
             * @returns incremental `ICPResult` of current iteration 
            **/
            ICPResult estimate_transform() override;

            /**
            * Generates correspondences based on nearest neighbour criterion to provide indices of
            * matched points and computes normals
            **/
            void determine_correspondences() override;

            /**
             * Updates Reference and Query scans using provided scan. Resets internal state and flags
             * @param scan current scan
            **/
            void prepare_for_next_scan(const std::vector<Eigen::Vector2d>& scan) override;
    };

    /* ICP class which provides modular scan alignment. Just initialise with constructor and initial scan
    and call `register_scan` whenever a new scan is available. The class handles data association, outlier
    removal, transform estimation, and scan transform. Upon presenting a new scan, the previous is moved to
    the reference, allowing incremental and iterative scan matching. */
    class ICP {
        private:
            int _max_iterations = 50;                                   // maximum iterations for scan alignment

            double _error_threshold = 1e-8;                             // keeps scan matching until error shrinks below threshold (default 1e-8)

            ICP_Mode& _icp_mode;                                        // mode for ICP (pt2pt, pt2plane, or plane2plane (future))
            
            bool _verbose = false;                                      // flag for verbose output

            /**
             * checks if current number of iteration is within permissible range
             * @param iterative result of current iteration
             * @returns `true` if in range, else `false`
            **/
            bool check_iteration(const ICPResult& iterative) const;

            /**
             * checks if error of current iteration is within permissible range
             * @param iterative result of current iteration
             * @returns `true` if <= threshold, else `false`
            **/
            bool check_error_threshold(const ICPResult& iterative) const;
            
        public:

            /**
             * Can be called to instantiate even when no scan is available. Must be followed by
             * `set_reference_scan` before you can `register_scan`
             * default config: `max_iterations`: 50, `_error_threshold`: 1e-8
             * @param mode `Pt2Pt`, `Pt2Plane`, or `Plane2Plane`
             * @param max_iterations maximum iterations to run ICP
             * @param error_threshold threshold to accept scan match
            **/
            explicit ICP(ICP_Mode& mode, const int max_iters = 50, const double error_threshold = 1e-8);

            /**
             * Receives a new scan, estimates transformation
             * @param scan current scan
             * @returns `ICPResult` total `R`, `t`, and `error` after ICP `iterations`
            **/
            ICPResult register_scan(const std::vector<Eigen::Vector2d>& scan);

            /**
             * Manually set a scan (useful if ICP instantiated without reference)
             * @param scan current scan
            **/
            void set_reference_scan(const std::vector<Eigen::Vector2d>& scan);

            /**
             * Change the verbose output flag
             * @param flag 
            **/
            void set_verbose(bool flag);
    };
};