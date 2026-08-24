#include "graph_slam/motion_model.hpp"

#include <iostream>

using namespace graph_slam::motion_model;
             
MotionModel::MotionModel()
    : start_robot_pose_(Eigen::Isometry3d::Identity()),
      current_node_pose_(Eigen::Isometry3d::Identity()),
      last_node_odom_pose_(Eigen::Isometry3d::Identity()),
      last_odom_pose_(Eigen::Isometry3d::Identity())
{
}

MotionModel::MotionModel(const Params &params, const Eigen::Isometry3d &initial_pose)
    : params_(params),
      start_robot_pose_(initial_pose),
      current_node_pose_(initial_pose),
      last_node_odom_pose_(Eigen::Isometry3d::Identity()),
      last_odom_pose_(Eigen::Isometry3d::Identity())
{
}

void MotionModel::setImuOrientation(const Eigen::Quaterniond &imu_orientation)
{
    imu_orientation_ = imu_orientation.normalized();
    have_imu_ = true;
}

double MotionModel::yawOf(const Eigen::Matrix3d &R)
{
    return std::atan2(R(1, 0), R(0, 0));
}

double MotionModel::yawOf(const Eigen::Quaterniond &q)
{
    return std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()), 1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
}

Eigen::Isometry3d MotionModel::livePose() const
{
    const Eigen::Isometry3d delta = last_node_odom_pose_.inverse() * last_odom_pose_;
    return current_node_pose_ * delta;
}

OdometryEdge MotionModel::update(const Eigen::Isometry3d &odom_pose)
{
    OdometryEdge edge;

    // For the first node
    if (!have_last_odom_)
    {
        last_node_odom_pose_ = odom_pose;
        last_odom_pose_ = odom_pose;
        imu_orientation_at_node_ = imu_orientation_;
        have_last_odom_ = true;

        edge.is_new_node = false;
        edge.node_pose = current_node_pose_;
        return edge;
    }

    last_odom_pose_ = odom_pose;

    // Relative motion since the last keyframe, expressed in that keyframe's frame.
    Eigen::Isometry3d rel = last_node_odom_pose_.inverse() * odom_pose;

    double dtrans = rel.translation().head<2>().norm(); // planar translation
    double dyaw = yawOf(rel.rotation());                // wheel-derived heading change

    // Optionally trust the IMU for heading instead of the wheels.
    // if (params_.use_imu_yaw && have_imu_)
    // {
    //     dyaw = yawOf(Eigen::Quaterniond(imu_orientation_at_node_.inverse() * imu_orientation_));
    //     // Rebuild the relative rotation as a pure-yaw (planar) rotation.
    //     Eigen::Isometry3d rel_imu = Eigen::Isometry3d::Identity();
    //     rel_imu.translation() = rel.translation();
    //     rel_imu.linear() = Eigen::AngleAxisd(dyaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    //     rel = rel_imu;
    // }

    // Not enough motion yet -> no new node.
    if (dtrans < params_.trans_threshold && std::abs(dyaw) < params_.rot_threshold)
    {
        edge.is_new_node = false;
        edge.node_pose = current_node_pose_;
        return edge;
    }

    // Decompose the motion into rotate-translate-rotate (rot1, trans, rot2).
    double rot1, rot2;
    if (dtrans < 1e-6)
    {
        rot1 = 0.0; // pure rotation: rot1 undefined, fold everything into rot2
        rot2 = dyaw;
    }
    else
    {
        rot1 = std::atan2(rel.translation().y(), rel.translation().x());
        rot2 = dyaw - rot1;
    }

    // Assemble the edge: z_ij, Omega_ij, and a seed global pose.
    std::cout<< "MotionModel::update: new node created"<< std::endl;
    edge.is_new_node = true;
    edge.relative_transform = rel;
    edge.information = computeInformationMatrix(rot1, dtrans, rot2);

    current_node_pose_ = current_node_pose_ * rel;
    edge.node_pose = current_node_pose_;

    // Advance the keyframe references.
    last_node_odom_pose_ = odom_pose;
    imu_orientation_at_node_ = imu_orientation_;

    return edge;
}

Eigen::Matrix<double, 6, 6> MotionModel::computeInformationMatrix(double rot1, double trans, double rot2) const
{
    constexpr int X = 0, Y = 1, YAW = 5;

    // Control-space variances grow with the amount of turning and driving.
    const double s_rot1 = params_.alpha1 * rot1 * rot1 + params_.alpha2 * trans * trans + params_.min_rot_var;
    const double s_trans = params_.alpha3 * trans * trans + params_.alpha4 * (rot1 * rot1 + rot2 * rot2) + params_.min_trans_var;
    const double s_rot2 = params_.alpha1 * rot2 * rot2 + params_.alpha2 * trans * trans + params_.min_rot_var;

    Eigen::Matrix3d M = Eigen::Matrix3d::Zero();
    M.diagonal() << s_rot1, s_trans, s_rot2;

    // Jacobian of (x, y, yaw) w.r.t. (rot1, trans, rot2). The starting heading is
    // 0 because the motion is expressed in the previous node's own frame.
    Eigen::Matrix3d G;
    G << -trans * std::sin(rot1), std::cos(rot1), 0.0,
        trans * std::cos(rot1), std::sin(rot1), 0.0,
        1.0, 0.0, 1.0;

    Eigen::Matrix3d cov_xyyaw = G * M * G.transpose();

    // Floor the pose covariance diagonal. A pure in-place rotation (trans = 0)
    // otherwise yields zero lateral variance and a singular, non-invertible
    // covariance; this keeps Omega well defined and positive-definite.
    cov_xyyaw(0, 0) += params_.min_trans_var;
    cov_xyyaw(1, 1) += params_.min_trans_var;
    cov_xyyaw(2, 2) += params_.min_rot_var;

    if (params_.use_imu_yaw && have_imu_)
    {
        // A gyro/AHRS gives much tighter heading: decouple and shrink the yaw block.
        cov_xyyaw(2, 0) = cov_xyyaw(0, 2) = 0.0;
        cov_xyyaw(2, 1) = cov_xyyaw(1, 2) = 0.0;
        cov_xyyaw(2, 2) = params_.imu_yaw_var;
    }

    // Scatter the planar 3x3 covariance into the full 6-DoF block and pin the
    // out-of-plane DoF (z, roll, pitch) with a small variance.
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Zero();
    cov(2, 2) = params_.planar_var; // z
    cov(3, 3) = params_.planar_var; // roll
    cov(4, 4) = params_.planar_var; // pitch

    const int idx[3] = {X, Y, YAW};
    for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b)
            cov(idx[a], idx[b]) = cov_xyyaw(a, b);

    // Inverting a matrix with a large dynamic range leaves tiny float asymmetry;
    // symmetrise so downstream solvers (g2o, Ceres) see an exact Omega = Omega^T.
    Eigen::Matrix<double, 6, 6> information = cov.inverse();
    return 0.5 * (information + information.transpose());
}
