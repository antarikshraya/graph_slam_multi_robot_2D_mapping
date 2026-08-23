#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include <tf2_ros/transform_broadcaster.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

// Replace with your actual ICP library header / types.
#include "graph_slam/icp.hpp"
#include "graph_slam/motion_model.hpp"
#include "graph_slam/graph_slam.hpp"

class IcpScanMatcherNode : public rclcpp::Node
{
public:
    IcpScanMatcherNode()
        : Node("icp_scan_matcher"), initialized_(false)
    {
        // Parameter so the topic is easy to remap without recompiling.
        const std::string scan_topic =
            this->declare_parameter<std::string>("scan_topic", "/TT_robot0/lidar_2d");

        // SensorDataQoS() = best-effort, depth 5
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            scan_topic, rclcpp::SensorDataQoS(),
            std::bind(&IcpScanMatcherNode::scanCallback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Subscribed to '%s'", scan_topic.c_str());

        // Parameter so the topic is easy to remap without recompiling.
        const std::string wheel_odom_topic =
            this->declare_parameter<std::string>("wheel_odom_topic", "/TT_robot0/wheel_odom");

        // SensorDataQoS() = best-effort, depth 5
        wheel_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            wheel_odom_topic, rclcpp::SensorDataQoS(),
            std::bind(&IcpScanMatcherNode::odomCallback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Subscribed to '%s'", wheel_odom_topic.c_str());

        graph_slam::motion_model::MotionModel mm(getParams(), getInitialPosition());
        mm_ = mm;

        // for visualisation
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        path_pub_TT_robot0_ = this->create_publisher<nav_msgs::msg::Path>(
            "/TT_robot0/graph_slam/estimated_path", 10);

        estimated_path_.header.frame_id = "odom";
    }

private:
    const graph_slam::motion_model::MotionModel::Params getParams()
    {
        graph_slam::motion_model::MotionModel::Params params;
        params.trans_threshold = 0.5;
        params.rot_threshold = 0.5;

        params.alpha1 = 0.05;
        params.alpha2 = 0.01;
        params.alpha3 = 0.05;
        params.alpha4 = 0.01;

        params.min_trans_var = 1e-4;
        params.min_rot_var = 1e-4;

        params.planar_var = 1e-6;
        params.use_imu_yaw = false;
        params.imu_yaw_var = 1e-4;

        return params;
    }

    const Eigen::Isometry3d getInitialPosition()
    {
        Eigen::Isometry3d start_robot_pose = Eigen::Isometry3d::Identity();
        start_robot_pose.translation() = Eigen::Vector3d(1.0, 1.0, 0.25);

        Eigen::AngleAxisd rollAngle(0.0, Eigen::Vector3d::UnitX());
        Eigen::AngleAxisd pitchAngle(0.0, Eigen::Vector3d::UnitY());
        Eigen::AngleAxisd yawAngle(-0.9, Eigen::Vector3d::UnitZ());

        Eigen::Quaterniond quat_rot = yawAngle * pitchAngle * rollAngle;

        start_robot_pose.linear() = quat_rot.toRotationMatrix();

        return start_robot_pose;
    }

    // Convert ranges + angles to 2D points, dropping NaN/inf/out-of-range returns.
    std::vector<Eigen::Vector2d> toPointCloud(const sensor_msgs::msg::LaserScan &scan)
    {
        std::vector<Eigen::Vector2d> points;
        // points.reserve(scan.ranges.size());

        for (size_t i = 0; i < scan.ranges.size(); ++i)
        {
            const float r = scan.ranges[i];
            // skip invalid measurement
            if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max)
            {
                continue;
            }
            const float angle = scan.angle_min + static_cast<float>(i) * scan.angle_increment;
            Eigen::Vector2d vec(r * std::cos(angle), r * std::sin(angle));
            points.push_back(vec);
        }
        return points;
    }

    // Only for visualisation
    void publishPose(const Eigen::Isometry3d &pose, const rclcpp::Time &stamp)
    {
        // 1. Broadcast TF: odom -> base_link (your estimated version)
        geometry_msgs::msg::TransformStamped tf_msg = tf2::eigenToTransform(pose);
        tf_msg.header.stamp = stamp;
        tf_msg.header.frame_id = "odom";
        tf_msg.child_frame_id = "base_link_slam"; // ← different name to avoid conflict
        tf_broadcaster_->sendTransform(tf_msg);

        // 2. Append to path and publish
        geometry_msgs::msg::PoseStamped ps;
        ps.header.stamp = stamp;
        ps.header.frame_id = "odom";
        ps.pose = tf2::toMsg(Eigen::Affine3d(pose)); // Isometry3d → Pose
        estimated_path_.header.stamp = stamp;
        estimated_path_.header.frame_id = "odom";
        estimated_path_.poses.push_back(ps);
        path_pub_TT_robot0_->publish(estimated_path_);
    }

    // callbacks
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        // Convert the scan into Cartesian points for ICP. We have to create a function in ICP library to do this.
        current_cloud_ = toPointCloud(*msg);

        if (current_cloud_.empty())
        {
            RCLCPP_WARN(this->get_logger(), "Empty scan after filtering, skipping.");
            return;
        }

        if (!initialized_)
        {
            // One-time init with the first scan (sets the reference/source cloud).
            // icp_.emplace(std::make_shared<std::vector<Eigen::Vector2d>>(current_cloud_), 50);
            icp_.set_reference_scan(current_cloud_);
            initialized_ = true;
            RCLCPP_INFO(this->get_logger(),
                        "ICP initialized with first scan (%zu points).", current_cloud_.size());
            pg_.addNode(getInitialPosition(), current_cloud_);
            return;
        }

        // Register the current scan against the stored reference.

        // RCLCPP_INFO(this->get_logger(),
        //             "Registered scan: x=%.3f y=%.3f theta=%.3f",
        //             transform.x, transform.y, transform.theta);
        // RCLCPP_INFO(this->get_logger(),
        //             "ICP received scan (%zu points).", cloud->size());

        // TODO: turn `transform` into an edge constraint for your pose graph.
    }

    void printIsometry3d(const Eigen::Isometry3d &T, const std::string &name = "Transform")
    {
        std::stringstream ss;
        // Format: 3 decimal places, fixed width of 9 characters per element
        ss << std::fixed << std::setprecision(3);

        ss << "\n================ " << name << " ================\n";
        for (int i = 0; i < 4; ++i)
        {
            ss << "| ";
            for (int j = 0; j < 4; ++j)
            {
                ss << std::setw(9) << T.matrix()(i, j) << " ";
            }
            ss << "|\n";
        }
        ss << "=============================================";

        RCLCPP_INFO(this->get_logger(), "%s", ss.str().c_str());
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        Eigen::Isometry3d odometry = Eigen::Isometry3d::Identity();
        odometry.translation() << msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z;

        Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x, msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);

        odometry.linear() = q.toRotationMatrix();

        // printIsometry3d(odometry, "Odometry");

        // TODO: turn `transform` into an edge constraint for pose graph.
        graph_slam::motion_model::OdometryEdge odom_edge = mm_.update(odometry);

        if (odom_edge.is_new_node)
        {

            // removed !icp_
            if (!initialized_ || current_cloud_.empty())
            {
                RCLCPP_WARN(this->get_logger(), "ICP not ready, skipping new node.");
                return;
            }

            // removed .value()
            graph_slam::icp::ICPResult result = icp_.register_scan(current_cloud_);
            Eigen::Isometry3d icp_transformation = Eigen::Isometry3d::Identity();
            icp_transformation.linear().block<2, 2>(0, 0) = result.R;
            icp_transformation.translation() = Eigen::Vector3d(result.t.x(), result.t.y(), 0.0);

            Eigen::Matrix<double, 6, 6> information_matrix_icp = Eigen::Matrix<double, 6, 6>::Identity();

            double eps = 1e-6;
            double trans_info = 1.0 / (result.error * result.error + eps);
            double rot_info = trans_info; // you may tune this separately

            information_matrix_icp(0, 0) = trans_info; // x
            information_matrix_icp(1, 1) = trans_info; // y
            information_matrix_icp(2, 2) = trans_info; // z (if planar, keep small)
            information_matrix_icp(3, 3) = rot_info;   // roll
            information_matrix_icp(4, 4) = rot_info;   // pitch
            information_matrix_icp(5, 5) = rot_info;   // yaw

            // rclcpp::Time now = this->get_clock()->now();
            // publishPose(odom_edge.node_pose, now);

            uint32_t old_node_index = pg_.latestNodeIndex();
            uint32_t new_node_index = pg_.addNode(odom_edge.node_pose, current_cloud_);
            pg_.addEdge(old_node_index, new_node_index, odom_edge.relative_transform, odom_edge.information, graph_slam::PoseEdge::Type::Odometry);
            pg_.addEdge(old_node_index, new_node_index, icp_transformation, information_matrix_icp, graph_slam::PoseEdge::Type::ScanMatching);
            printIsometry3d(icp_transformation, "ICP Edge Relative Transform");
            printIsometry3d(odom_edge.node_pose, "Odometry Edge Relative Transform");
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

    const int max_iters = 50;
    const double error_threshold = 1e-8;
    graph_slam::icp::Pt2Pt mode;

    graph_slam::icp::ICP icp_{mode, max_iters, error_threshold};
    // std::optional<graph_slam::icp::ICP> icp_;
    bool initialized_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_odom_sub_;
    graph_slam::motion_model::MotionModel mm_;

    graph_slam::PoseGraph pg_;

    std::vector<Eigen::Vector2d> current_cloud_;

    // for visualization
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_TT_robot0_;
    nav_msgs::msg::Path estimated_path_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<IcpScanMatcherNode>());
    rclcpp::shutdown();
    return 0;
}