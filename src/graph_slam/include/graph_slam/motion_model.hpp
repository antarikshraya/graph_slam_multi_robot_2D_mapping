#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace graph_slam::motion_model
{
    struct OdometryEdge
    {
        bool is_new_node = false;

        // z_ij pose of the new node expressed in the previous node's frame
        Eigen::Isometry3d relative_transform = Eigen::Isometry3d::Identity();

        // Omega_ij -> x, y, z, roll, pitch, yaw
        Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Identity();

        // Global pose of the new node
        Eigen::Isometry3d node_pose = Eigen::Isometry3d::Identity();
    };

    class MotionModel
    {

    public:
        struct Params
        {
            double trans_threshold = 0.25;
            double rot_threshold = 0.25;

            double alpha1 = 0.05;
            double alpha2 = 0.01;
            double alpha3 = 0.05;
            double alpha4 = 0.01;

            // Floor variances so the information stays finite for tiny motions.
            double min_trans_var = 1e-4; // [m^2]
            double min_rot_var = 1e-4;   // [rad^2]

            // A wheeled robot lives on a plane: pin z/roll/pitch near zero with a small
            // variance, i.e. large information on those out-of-plane DoF.
            double planar_var = 1e-6;

            // When enabled, the relative yaw and its variance come from the gyro/AHRS
            // instead of the wheels (wheels are worst at heading).
            bool use_imu_yaw = false;
            double imu_yaw_var = 1e-4; // [rad^2]
        };
        
        MotionModel();

        explicit MotionModel(const Params &params, const Eigen::Isometry3d &initial_pose = Eigen::Isometry3d::Identity());

        OdometryEdge update(const Eigen::Isometry3d &odom_pose);
        void setImuOrientation(const Eigen::Quaterniond &imu_orientation);

        const Eigen::Isometry3d &currentNodePose() const { return current_node_pose_; }
        Eigen::Isometry3d livePose() const;

        const Params &params() const { return params_; }

    private:
        Eigen::Matrix<double, 6, 6> computeInformationMatrix(double rot1, double trans, double rot2) const;
        static double yawOf(const Eigen::Matrix3d &R);
        static double yawOf(const Eigen::Quaterniond &q);

        Params params_;

        Eigen::Isometry3d start_robot_pose_;
        // When we realise a motion greater than threshold, we update this
        Eigen::Isometry3d current_node_pose_;
        // This is the node updated at every scan matching
        Eigen::Isometry3d last_node_odom_pose_;
        // This stores every new iteration when a new odom is received
        Eigen::Isometry3d last_odom_pose_;

        bool have_last_odom_ = false;

        bool have_imu_ = false;
        Eigen::Quaterniond imu_orientation_ = Eigen::Quaterniond::Identity();
        Eigen::Quaterniond imu_orientation_at_node_ = Eigen::Quaterniond::Identity();
    };
} // namespace graph_slam::motion_model