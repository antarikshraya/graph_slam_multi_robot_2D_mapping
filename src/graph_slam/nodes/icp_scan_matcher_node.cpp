#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

// Replace with your actual ICP library header / types.
#include "graph_slam/icp.hpp"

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
    }

private:
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        // Convert the scan into Cartesian points for ICP. We have to create a function in ICP library to do this.
        std::shared_ptr<std::vector<graph_slam::icp::Point2D>> cloud = toPointCloud(*msg);

        if (cloud->empty())
        {
            RCLCPP_WARN(this->get_logger(), "Empty scan after filtering, skipping.");
            return;
        }

        if (!initialized_)
        {
            // One-time init with the first scan (sets the reference/source cloud).

            icp_.init(cloud);
            initialized_ = true;
            RCLCPP_INFO(this->get_logger(),
                        "ICP initialized with first scan (%zu points).", cloud->size());
            return;
        }

        // Register the current scan against the stored reference.
        // const Transform2D transform = icp_.registerScan(cloud);

        // RCLCPP_INFO(this->get_logger(),
        //             "Registered scan: x=%.3f y=%.3f theta=%.3f",
        //             transform.x, transform.y, transform.theta);
        RCLCPP_INFO(this->get_logger(),
                    "ICP received scan (%zu points).", cloud->size());

        // TODO: turn `transform` into an edge constraint for your pose graph.
    }

    // Convert ranges + angles to 2D points, dropping NaN/inf/out-of-range returns.
    std::shared_ptr<std::vector<graph_slam::icp::Point2D>> toPointCloud(const sensor_msgs::msg::LaserScan &scan)
    {
        std::shared_ptr<std::vector<graph_slam::icp::Point2D>> points = std::make_shared<std::vector<graph_slam::icp::Point2D>>();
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
            points->push_back({r * std::cos(angle), r * std::sin(angle)});
        }
        return points;
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    graph_slam::icp::Icp icp_;
    bool initialized_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<IcpScanMatcherNode>());
    rclcpp::shutdown();
    return 0;
}