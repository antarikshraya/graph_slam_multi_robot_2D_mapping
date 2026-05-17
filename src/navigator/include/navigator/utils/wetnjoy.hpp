#pragma once

#include "rclcpp/rclcpp.hpp"

#include <sensor_msgs/msg/joy.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

namespace navigator::Utils
{
  class Wetnjoy
  {
  public:
    explicit Wetnjoy(rclcpp::Node::SharedPtr node);
    void publishCmdVel();
    void joystickCallback(const sensor_msgs::msg::Joy::SharedPtr msg);

  private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
    rclcpp::TimerBase::SharedPtr publish_timer_;

    bool connected_ = false;

    std::vector<double> raw_axes_;
    std::vector<bool> buttons_;
    std::vector<bool> prev_buttons_;
  };
} // namespace Utils