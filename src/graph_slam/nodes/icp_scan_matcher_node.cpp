#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include <tf2_ros/transform_broadcaster.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

// Replace with your actual ICP library header / types.
#include "graph_slam/icp.hpp"
#include "graph_slam/motion_model.hpp"
#include "graph_slam/graph_slam.hpp"
#include "graph_slam/map.hpp"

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

        // Publisher for the rasterized occupancy grid map.
        // transient_local + depth 1 so late-joining subscribers (RViz) get the
        // latest map even though it is only published on new nodes.
        map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "map", rclcpp::QoS(1).transient_local());

        // Parameters so the TF frames can be remapped per robot without recompiling.
        map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
        odom_frame_ = this->declare_parameter<std::string>("odom_frame", "TT_robot0/odom");
        base_link_frame_ = this->declare_parameter<std::string>("base_link_frame", "TT_robot0/base_link");

        // Dynamic broadcaster used for:
        //   odom -> base_link  (from wheel odometry), and
        //   map  -> odom       (the SLAM correction, which changes as the map grows).
        // map -> odom must be a *dynamic* transform: it is updated on every new
        // keyframe, and RViz/tf2 treat /tf_static as immutable.
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        // Republish the latest map periodically so late-joining (volatile QoS)
        // subscribers such as RViz's Map display always receive a copy, even
        // when no new keyframe has been added recently.
        map_timer_ = this->create_wall_timer(std::chrono::seconds(1), [this]()
        {
            if (latest_map_)
            {
                map_pub_->publish(*latest_map_);
            }
        });

        graph_slam::motion_model::MotionModel mm(getParams(), getInitialPosition());
        mm_ = mm;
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

    // Publish map -> odom. This is the SLAM "correction" transform that places
    // the robot's odometry frame inside the map frame. It is updated whenever a
    // new node is added so the robot stays aligned with the rasterized map.
    //
    // This must be broadcast as a normal (dynamic) transform: it changes every
    // time the map is updated, and tf2 caches /tf_static transforms as if they
    // never change, which is what made the robot snap back to its old pose.
    void publishMapToOdom(const rclcpp::Time &stamp)
    {
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = stamp;
        t.header.frame_id = map_frame_;
        t.child_frame_id = odom_frame_;

        const Eigen::Vector3d p = map_to_odom_.translation();
        const Eigen::Quaterniond q(map_to_odom_.rotation());
        t.transform.translation.x = p.x();
        t.transform.translation.y = p.y();
        t.transform.translation.z = p.z();
        t.transform.rotation.x = q.x();
        t.transform.rotation.y = q.y();
        t.transform.rotation.z = q.z();
        t.transform.rotation.w = q.w();

        tf_broadcaster_->sendTransform(t);
    }

    // Convert the internal GridMap into a nav_msgs/OccupancyGrid and publish it.
    void publishMap(const graph_slam::GridMap &map)
    {
        nav_msgs::msg::OccupancyGrid grid;
        grid.header.stamp = this->get_clock()->now();
        grid.header.frame_id = map_frame_;

        grid.info.resolution = map.resolution;
        grid.info.width = map.width;
        grid.info.height = map.height;

        // Cell (0,0) corner in world coordinates.
        grid.info.origin.position.x = map.origin_x;
        grid.info.origin.position.y = map.origin_y;
        grid.info.origin.position.z = 0.0;
        grid.info.origin.orientation.w = 1.0;

        grid.data.assign(map.data.begin(), map.data.end());

        latest_map_ = grid;
        map_pub_->publish(grid);
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        // Broadcast odom -> base_link from the wheel odometry so the TF tree
        // (map -> odom -> base_link -> sensor frames) is complete and the robot
        // renders in RViz even when the simulator does not publish this TF.
        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = msg->header.stamp;
        tf.header.frame_id = odom_frame_;
        tf.child_frame_id = base_link_frame_;
        tf.transform.translation.x = msg->pose.pose.position.x;
        tf.transform.translation.y = msg->pose.pose.position.y;
        tf.transform.translation.z = msg->pose.pose.position.z;
        tf.transform.rotation = msg->pose.pose.orientation;
        tf_broadcaster_->sendTransform(tf);

        Eigen::Isometry3d odometry = Eigen::Isometry3d::Identity();
        odometry.translation() << msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z;

        Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x, msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);

        odometry.linear() = q.toRotationMatrix();

        // Anchor the map -> odom transform on the very first odometry message so
        // the robot's odometry frame lands on the SLAM map's start pose.
        if (!have_map_to_odom_)
        {
            map_to_odom_ = getInitialPosition() * odometry.inverse();
            have_map_to_odom_ = true;
        }

        // printIsometry3d(odometry, "Odometry");
        // RCLCPP_INFO(this->get_logger(), "%s", "odomCallback running");

        // TODO: turn `transform` into an edge constraint for pose graph.
        graph_slam::motion_model::OdometryEdge odom_edge = mm_.update(odometry);

        if (odom_edge.is_new_node)
        {   RCLCPP_INFO(this->get_logger(), "New node being created now using odometry");

            // removed !icp_
            if (!initialized_ || current_cloud_.empty())
            {
                RCLCPP_WARN(this->get_logger(), "ICP not ready, skipping new node.");
                return;
            }

            // Seed ICP with the wheel-odometry delta between the last keyframe
            // and now. Without this seed, scan-to-scan ICP starts from identity
            // and cannot see forward motion in featureless corridors, so the new
            // node collapses onto the previous one and the map overlaps.
            // ICP maps the current scan into the previous scan frame. The
            // odometry edge is previous -> current, so invert it for ICP's
            // initial current -> previous guess.
            const Eigen::Isometry3d current_to_previous = odom_edge.relative_transform.inverse();
            const Eigen::Matrix2d R0 = current_to_previous.linear().block<2, 2>(0, 0);
            const Eigen::Vector2d t0(current_to_previous.translation().x(),
                                     current_to_previous.translation().y());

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

            // ICP returns current -> previous. Convert it to previous ->
            // current before composing the new map-frame node pose.
            Eigen::Isometry3d previous_to_current = icp_transformation.inverse();
            Eigen::Isometry3d icp_node_pose_ = pg_.node(pg_.latestNodeIndex()).pose * previous_to_current;

            // Keep the robot locked to the map: the latest node pose is the
            // robot's map-frame pose and `odometry` is its odom-frame pose, so
            // map->odom = node_pose * odometry^-1.
            map_to_odom_ = icp_node_pose_ * odometry.inverse();

            uint32_t old_node_index = pg_.latestNodeIndex();
            uint32_t new_node_index = pg_.addNode(icp_node_pose_, current_cloud_);

            pg_.addEdge(old_node_index, new_node_index, odom_edge.relative_transform, odom_edge.information, graph_slam::PoseEdge::Type::Odometry);
            pg_.addEdge(old_node_index, new_node_index, previous_to_current, information_matrix_icp, graph_slam::PoseEdge::Type::ScanMatching);

            RCLCPP_INFO(this->get_logger(), "Nodes and edges added");
            
            printIsometry3d(previous_to_current, "ICP Edge Relative Transform");

            graph_slam::MapRasterizer map_rasterizer;
            graph_slam::GridMap map_output = map_rasterizer.buildMap(pg_);
            RCLCPP_INFO(this->get_logger(), "Map Built");

            publishMap(map_output);

            RCLCPP_INFO(this->get_logger(), "%s", "Published updated map after adding new node.");

            // printIsometry3d(odom_edge.node_pose, "Odometry Edge Relative Transform");
        }

        // Publish map -> odom on every odometry message so the correction stays
        // fresh in the tf buffer (dynamic transforms are not latched). Between
        // keyframes the value is constant, so the robot simply follows wheel
        // odometry; on a new keyframe it jumps to the latest SLAM pose.
        publishMapToOdom(tf.header.stamp);
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

    const int max_iters = 50;
    const double error_threshold = 1e-4;
    graph_slam::icp::Pt2Pt mode;

    graph_slam::icp::ICP icp_{mode, max_iters, error_threshold};
    // std::optional<graph_slam::icp::ICP> icp_;
    bool initialized_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_odom_sub_;
    graph_slam::motion_model::MotionModel mm_;

    graph_slam::PoseGraph pg_;

    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;

    std::vector<Eigen::Vector2d> current_cloud_;

    nav_msgs::msg::Path estimated_path_;

    // TF frames (configurable per robot).
    std::string map_frame_;
    std::string odom_frame_;
    std::string base_link_frame_;

    // map -> odom correction: anchors the robot's odometry frame in the map
    // frame. Computed on the first odometry message and updated at each node.
    Eigen::Isometry3d map_to_odom_ = Eigen::Isometry3d::Identity();
    bool have_map_to_odom_ = false;

    // Broadcasts odom -> base_link (wheel odometry) and map -> odom (SLAM
    // correction) as dynamic transforms.
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // Latest map, republished periodically for late-joining RViz subscribers.
    std::optional<nav_msgs::msg::OccupancyGrid> latest_map_;
    rclcpp::TimerBase::SharedPtr map_timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<IcpScanMatcherNode>());
    rclcpp::shutdown();
    return 0;
}