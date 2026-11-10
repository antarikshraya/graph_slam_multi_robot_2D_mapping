#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iterator>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <tf2/exceptions.hpp>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

// Replace with your actual ICP library header / types.
#include "graph_slam/icp.hpp"
#include "graph_slam/kernel.hpp"
#include "graph_slam/motion_model.hpp"
#include "graph_slam/graph_slam.hpp"
#include "graph_slam/map.hpp"

#include "graph_slam/utils.hpp"
class CentralServerNode : public rclcpp::Node
{
public:
    CentralServerNode()
        : Node("central_server"), initialized_(false)
    {
        const std::string scan_topic = this->declare_parameter<std::string>("scan_topic", "/TT_robot0/lidar_2d");
        // SensorDataQoS() = best-effort, depth 5
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            scan_topic, rclcpp::SensorDataQoS(),
            std::bind(&CentralServerNode::scanCallback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Subscribed to '%s'", scan_topic.c_str());

        const std::string wheel_odom_topic = this->declare_parameter<std::string>("wheel_odom_topic", "/TT_robot0/wheel_odom");
        // SensorDataQoS() = best-effort, depth 5
        wheel_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            wheel_odom_topic, rclcpp::SensorDataQoS(),
            std::bind(&CentralServerNode::odomCallback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Subscribed to '%s'", wheel_odom_topic.c_str());

        // Publisher for the rasterized occupancy grid map.
        // transient_local + depth 1 so late-joining subscribers (RViz) get the
        // latest map even though it is only published on new nodes.
        map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "map", rclcpp::QoS(1).durability_volatile());

        // Parameters so the TF frames can be remapped per robot without recompiling.
        map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
        odom_frame_ = this->declare_parameter<std::string>("odom_frame", "TT_robot0/odom");
        base_link_frame_ = this->declare_parameter<std::string>("base_link_frame", "TT_robot0/base_link");

        // Dynamic broadcaster used for:
        //   odom -> base_link  (from wheel odometry), and
        //   map  -> odom       (the SLAM correction, which changes as the map grows).
        // map -> odom must be a dynamic transform, it is updated on every new
        // keyframe, and RViz/tf2 treat /tf_static as immutable.
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        graph_slam::motion_model::MotionModel mm(getParams(), getInitialPosition());
        mm_ = mm;

        // Used for robust kernel in ICP
        robust_kernel_.set_param(0.2);
        pt2mode.set_kernel(robust_kernel_);
        pt2mode.set_correspondence_limits(1.0, 20, 0.1);
    }

private:
    struct ScanFrame
    {
        int64_t stamp_ns;
        std::vector<Eigen::Vector2d> points;
    };

    struct OdomSample
    {
        int64_t stamp_ns;
        Eigen::Isometry2d pose;
    };

    /** @brief Get the motion model parameters. */
    const graph_slam::motion_model::MotionModel::Params getParams()
    {
        graph_slam::motion_model::MotionModel::Params params;
        params.trans_threshold = 0.5;   // m
        params.rot_threshold = 0.5;     // rad

        params.alpha1 = 0.05;
        params.alpha2 = 0.01;
        params.alpha3 = 0.05;
        params.alpha4 = 0.01;

        params.min_trans_var = 1e-4;
        params.min_rot_var = 1e-4;

        params.use_imu_yaw = false;
        params.imu_yaw_var = 1e-4;

        return params;
    }

    /** @brief Get the initial robot position. */
    const Eigen::Isometry2d getInitialPosition()
    {
        Eigen::Isometry2d start_robot_pose = Eigen::Isometry2d::Identity();
        start_robot_pose.translation() = Eigen::Vector2d(1.0, 1.0);
        start_robot_pose.linear() = Eigen::Rotation2Dd(-0.9).toRotationMatrix();
        return start_robot_pose;
    }

    /**
     * @brief Convert ranges + angles to 2D points, dropping NaN/inf/out-of-range returns.
     * @param scan The LaserScan message to convert.
     * @return A vector of 2D points in the base_link frame.
     */
    std::vector<Eigen::Vector2d> toPointCloud(const sensor_msgs::msg::LaserScan &scan)
    {
        std::vector<Eigen::Vector2d> points;
        points.reserve(scan.ranges.size());

        const auto base_from_laser = tf_buffer_->lookupTransform(
            base_link_frame_, scan.header.frame_id, rclcpp::Time(scan.header.stamp),
            rclcpp::Duration::from_seconds(0.1));
        const auto &translation = base_from_laser.transform.translation;
        const auto &orientation = base_from_laser.transform.rotation;
        const double yaw = std::atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z));
        const Eigen::Rotation2Dd base_from_laser_rotation(yaw);
        const Eigen::Vector2d base_from_laser_translation(translation.x, translation.y);

        for (size_t i = 0; i < scan.ranges.size(); ++i)
        {
            const float r = scan.ranges[i];
            // skip invalid measurement
            if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max)
            {
                continue;
            }
            const float angle = scan.angle_min + static_cast<float>(i) * scan.angle_increment;
            const Eigen::Vector2d point_in_laser(r * std::cos(angle), r * std::sin(angle));
            points.push_back(base_from_laser_rotation * point_in_laser + base_from_laser_translation);
        }
        return points;
    }

    /**
     * @brief Convert odometry message to 2D pose.
     * @param msg The Odometry message to convert.
     * @return The 2D pose.
     */
    Eigen::Isometry2d poseFromOdometry(const nav_msgs::msg::Odometry &msg) const
    {
        Eigen::Isometry2d pose = Eigen::Isometry2d::Identity();
        pose.translation() << msg.pose.pose.position.x, msg.pose.pose.position.y;
        const auto &orientation = msg.pose.pose.orientation;
        const double yaw = std::atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z));
        pose.linear() = Eigen::Rotation2Dd(yaw).toRotationMatrix();
        return pose;
    }

    /**
     * @brief Interpolate odometry data to obtain a 2D pose at a specific timestamp.
     * @param stamp_ns The timestamp for which to interpolate.
     * @param pose The interpolated 2D pose.
     * @return True if interpolation was successful, false otherwise.
     */
    bool interpolateOdometry(int64_t stamp_ns, Eigen::Isometry2d &pose) const
    {
        if (odometry_history_.size() < 2 ||
            stamp_ns < odometry_history_.front().stamp_ns ||
            stamp_ns > odometry_history_.back().stamp_ns)
        {
            return false;
        }

        for (size_t i = 1; i < odometry_history_.size(); ++i)
        {
            const OdomSample &before = odometry_history_[i - 1];
            const OdomSample &after = odometry_history_[i];
            if (stamp_ns > after.stamp_ns)
            {
                continue;
            }

            const double interval_ns = static_cast<double>(after.stamp_ns - before.stamp_ns);
            if (interval_ns <= 0.0)
            {
                return false;
            }

            const double alpha = static_cast<double>(stamp_ns - before.stamp_ns) / interval_ns;
            const double yaw_before = std::atan2(before.pose.linear()(1, 0), before.pose.linear()(0, 0));
            const double yaw_after = std::atan2(after.pose.linear()(1, 0), after.pose.linear()(0, 0));
            const double yaw_delta = std::atan2(std::sin(yaw_after - yaw_before),
                                                std::cos(yaw_after - yaw_before));
            const double yaw = yaw_before + alpha * yaw_delta;

            pose = Eigen::Isometry2d::Identity();
            pose.translation() = (1.0 - alpha) * before.pose.translation() +
                                 alpha * after.pose.translation();
            pose.linear() = Eigen::Rotation2Dd(yaw).toRotationMatrix();
            return true;
        }
        return false;
    }

    /**
     * @brief Process a scan frame and update the SLAM map.
     * @param scan The scan frame to process.
     * @param odom_pose_at_scan The odometry pose at the time of the scan.
     */
    void processScan(const ScanFrame &scan, const Eigen::Isometry2d &odom_pose_at_scan)
    {
        if (!initialized_)
        {
            mm_.update(odom_pose_at_scan);
            icp_.set_reference_scan(scan.points);
            initialized_ = true;
            pg_.addNode(getInitialPosition(), scan.points);
            map_to_odom_ = getInitialPosition() * odom_pose_at_scan.inverse();
            have_map_to_odom_ = true;
            publishMapToOdom(rclcpp::Time(scan.stamp_ns));
            // RCLCPP_INFO(this->get_logger(), "ICP initialized with %zu points at scan timestamp.",
            //             scan.points.size());
            // RCLCPP_INFO(this->get_logger(), "ICP initialized with %zu points at scan timestamp.",
            //             pg_.node(pg_.latestNodeIndex()).pose.x(), pg_.node(pg_.latestNodeIndex()).pose.y());
            return;
        }

        const graph_slam::motion_model::OdometryEdge odom_edge = mm_.update(odom_pose_at_scan);
        if (!odom_edge.is_new_node)
        {
            return;
        }

        const Eigen::Isometry2d initial_guess = odom_edge.relative_transform;
        const graph_slam::icp::ICPResult result = icp_.register_scan(scan.points, initial_guess);

        Eigen::Isometry2d icp_correction = Eigen::Isometry2d::Identity();
        icp_correction.linear() = result.R;
        icp_correction.translation() = result.t;
        const Eigen::Isometry2d previous_to_current = icp_correction * initial_guess;
        // const Eigen::Isometry2d previous_to_current = initial_guess;

        const auto yawOf = [](const Eigen::Isometry2d &transform)
        {
            return std::atan2(transform.linear()(1, 0), transform.linear()(0, 0));
        };
        constexpr double kRadToDeg = 180.0 / M_PI;
        RCLCPP_INFO(this->get_logger(),
                    "ICP motion (deg): odom guess %.2f, correction %.2f, full %.2f; "
                    "translation %.3f m; RMS %.4f m; inliers %zu (%.1f%%)",
                    yawOf(initial_guess) * kRadToDeg,
                    yawOf(icp_correction) * kRadToDeg,
                    yawOf(previous_to_current) * kRadToDeg,
                    previous_to_current.translation().norm(), result.error,
                    result.correspondence_count, result.correspondence_ratio * 100.0);

        Eigen::Matrix3d information_matrix_icp = Eigen::Matrix3d::Identity();
        const double trans_info = 1.0 / (result.error * result.error + 1e-6);
        information_matrix_icp(0, 0) = trans_info;
        information_matrix_icp(1, 1) = trans_info;
        information_matrix_icp(2, 2) = trans_info;

        const uint32_t old_node_index = pg_.latestNodeIndex();
        const Eigen::Isometry2d icp_node_pose =
            pg_.node(old_node_index).pose * previous_to_current;
        const uint32_t new_node_index = pg_.addNode(icp_node_pose, scan.points);

        pg_.addEdge(old_node_index, new_node_index, odom_edge.relative_transform,
                    odom_edge.information, graph_slam::PoseEdge::Type::Odometry);
        pg_.addEdge(old_node_index, new_node_index, previous_to_current,
                    information_matrix_icp, graph_slam::PoseEdge::Type::ScanMatching);

        map_to_odom_ = icp_node_pose * odom_pose_at_scan.inverse();
        publishMapToOdom(rclcpp::Time(scan.stamp_ns));

        graph_slam::MapRasterizer map_rasterizer;
        publishMap(map_rasterizer.buildMap(pg_));
        RCLCPP_INFO(this->get_logger(), "Added keyframe and published updated map.");
    }

    /**
     * @brief Process pending scan frames.
     */
    void processPendingScans()
    {
        while (!pending_scans_.empty())
        {
            const ScanFrame &scan = pending_scans_.front();
            if (odometry_history_.empty())
            {
                return;
            }
            if (scan.stamp_ns < odometry_history_.front().stamp_ns)
            {
                RCLCPP_WARN(this->get_logger(), "Dropping scan older than odometry history; cannot interpolate pose.");
                pending_scans_.pop_front();
                continue;
            }
            if (scan.stamp_ns > odometry_history_.back().stamp_ns)
            {
                return;
            }

            Eigen::Isometry2d odom_pose_at_scan;
            if (!interpolateOdometry(scan.stamp_ns, odom_pose_at_scan))
            {
                return;
            }
            processScan(scan, odom_pose_at_scan);
            pending_scans_.pop_front();
        }
    }

    /**
     * @brief Callback for handling incoming laser scan messages.
     * @param msg The laser scan message.
     */
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        std::vector<Eigen::Vector2d> points;
        try
        {
            points = toPointCloud(*msg);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_WARN(this->get_logger(), "Could not transform scan from '%s' to '%s': %s",
                        msg->header.frame_id.c_str(), base_link_frame_.c_str(), ex.what());
            return;
        }

        if (points.empty())
        {
            RCLCPP_WARN(this->get_logger(), "Empty scan after filtering, skipping.");
            return;
        }

        const int64_t stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
        if (last_scan_stamp_ns_ && stamp_ns <= *last_scan_stamp_ns_)
        {
            RCLCPP_WARN(this->get_logger(), "Ignoring out-of-order or duplicate laser scan.");
            return;
        }

        pending_scans_.push_back({stamp_ns, std::move(points)});
        last_scan_stamp_ns_ = stamp_ns;
        constexpr size_t kMaxPendingScans = 100;
        if (pending_scans_.size() > kMaxPendingScans)
        {
            pending_scans_.pop_front();
            RCLCPP_WARN(this->get_logger(), "Dropping oldest queued laser scan; odometry is not keeping up.");
        }
        processPendingScans();
    }

    /**
     * @brief Publish the map -> odometry transform.
     * @param stamp The timestamp for the transform.
     */
    void publishMapToOdom(const rclcpp::Time &stamp)
    {
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = stamp;
        t.header.frame_id = map_frame_;
        t.child_frame_id = odom_frame_;

        const Eigen::Vector2d p = map_to_odom_.translation();
        const double yaw = std::atan2(map_to_odom_.linear()(1, 0), map_to_odom_.linear()(0, 0));
        t.transform.translation.x = p.x();
        t.transform.translation.y = p.y();
        t.transform.translation.z = 0.0;
        t.transform.rotation.x = 0.0;
        t.transform.rotation.y = 0.0;
        t.transform.rotation.z = std::sin(yaw / 2.0);
        t.transform.rotation.w = std::cos(yaw / 2.0);

        tf_broadcaster_->sendTransform(t);
    }

    /**
     * @brief Convert the internal GridMap into a nav_msgs/OccupancyGrid and publish it.
     * @param map The GridMap to publish.
     */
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

    /**
     * @brief Callback for handling incoming odometry messages.
     * @param msg The odometry message.
     */
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        const int64_t stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
        const Eigen::Isometry2d odometry = poseFromOdometry(*msg);
        if (!odometry_history_.empty() && stamp_ns < odometry_history_.back().stamp_ns)
        {
            RCLCPP_WARN(this->get_logger(), "Ignoring out-of-order wheel odometry sample.");
            return;
        }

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

        if (!odometry_history_.empty() && stamp_ns == odometry_history_.back().stamp_ns)
        {
            odometry_history_.back().pose = odometry;
        }
        else
        {
            odometry_history_.push_back({stamp_ns, odometry});
            constexpr size_t kMaxOdometrySamples = 500;
            if (odometry_history_.size() > kMaxOdometrySamples)
            {
                odometry_history_.pop_front();
            }
        }

        // Process any scans now bracketed by odometry, then publish the current
        // map -> odom correction at this odometry timestamp. The correction
        // stays fixed between keyframes, allowing map -> odom -> base_link to
        // follow raw odometry continuously.
        processPendingScans();
        if (have_map_to_odom_)
        {
            publishMapToOdom(tf.header.stamp);
        }

        // Publish map -> odom on every odometry message so the correction stays
        // fresh in the tf buffer (dynamic transforms are not latched). Between
        // keyframes the value is constant, so the robot simply follows wheel
        // odometry; on a new keyframe it jumps to the latest SLAM pose.
        publishMapToOdom(tf.header.stamp);
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

    const int max_iters = 100;
    const double error_threshold = 1e-4;

    graph_slam::kernel::Cauchy robust_kernel_;
    // graph_slam::icp::Pt2Plane pt2mode;
    graph_slam::icp::Pt2Pt_LS pt2mode;
    // graph_slam::icp::Pt2Pt pt2mode;

    graph_slam::icp::ICP icp_{pt2mode, max_iters, error_threshold};
    // std::optional<graph_slam::icp::ICP> icp_;
    bool initialized_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_odom_sub_;
    graph_slam::motion_model::MotionModel mm_;
    std::deque<ScanFrame> pending_scans_;
    std::deque<OdomSample> odometry_history_;
    std::optional<int64_t> last_scan_stamp_ns_;

    graph_slam::PoseGraph pg_;

    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;

    nav_msgs::msg::Path estimated_path_;

    // TF frames
    // TODO: to configure per robot
    std::string map_frame_;
    std::string odom_frame_;
    std::string base_link_frame_;

    // map -> odom correction: anchors the robot's odometry frame in the map
    // frame. Computed at the first scan and updated at each keyframe.
    Eigen::Isometry2d map_to_odom_ = Eigen::Isometry2d::Identity();
    bool have_map_to_odom_ = false;

    // Broadcasts odom -> base_link (wheel odometry) and map -> odom (SLAM
    // correction) as dynamic transforms.
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Latest map, republished periodically for late-joining RViz subscribers.
    std::optional<nav_msgs::msg::OccupancyGrid> latest_map_;
    rclcpp::TimerBase::SharedPtr map_timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CentralServerNode>());
    rclcpp::shutdown();
    return 0;
}