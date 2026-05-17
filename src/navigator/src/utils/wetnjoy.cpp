#include "navigator/utils/wetnjoy.hpp"

using namespace navigator::Utils;

Wetnjoy::Wetnjoy(rclcpp::Node::SharedPtr node) : node_(node)
{
  if (!node_)
    throw std::invalid_argument("Wetnjoy: node pointer must not be null");

  joy_sub_ = node_->create_subscription<sensor_msgs::msg::Joy>(
      "/joy",
      rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Joy::SharedPtr msg)
      {
        joystickCallback(msg);
      });

  cmd_vel_pub_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", rclcpp::SystemDefaultsQoS());

  const auto period = std::chrono::duration<double>(1.0 / 50.0);
  publish_timer_ = node_->create_wall_timer(period,
                                            [this]()
                                            { publishCmdVel(); });

  RCLCPP_INFO(node_->get_logger(),
              "JoystickHandler: joy='%s' → cmd_vel='%s' @ %.0f Hz | "
              "dead_zone=%.2f | alpha=%.2f | deadman_btn=%d",
              "/joy", "/cmd_vel",
              50.0, 0.05,
              0.2, 4);
};

void Wetnjoy::publishCmdVel()
{
  if (!connected_)
    return;

  // // Deadman check — publish zero and bail out if not held
  // if (config_.deadman_button >= 0 && !deadman_active_)
  // {
  //   publishZeroVelocity();
  //   return;
  // }

  // Build target twist from current (dead-zoned) axes
  geometry_msgs::msg::TwistStamped target;
  // target.linear.x = axisToVelocity(config_.axes.linear_x, config_.limits.max_linear_x);
  // target.linear.y = axisToVelocity(config_.axes.linear_y, config_.limits.max_linear_y);
  // target.angular.z = axisToVelocity(config_.axes.angular_z, config_.limits.max_angular_z);

  // Apply exponential moving average smoothing
  //   smoothed = alpha * target + (1 - alpha) * previous
  // smoothed_twist_.linear.x = smoothedValue(smoothed_twist_.linear.x, target.linear.x);
  // smoothed_twist_.linear.y = smoothedValue(smoothed_twist_.linear.y, target.linear.y);
  // smoothed_twist_.angular.z = smoothedValue(smoothed_twist_.angular.z, target.angular.z);

  cmd_vel_pub_->publish(target);
}

void Wetnjoy::joystickCallback(const sensor_msgs::msg::Joy::SharedPtr msg)
{
  connected_ = true;

  const int num_axes = static_cast<int>(msg->axes.size());
  const int num_buttons = static_cast<int>(msg->buttons.size());

  prev_buttons_ = buttons_;
  raw_axes_.resize(num_axes, 0.0);
  buttons_.resize(num_buttons, false);

  // std::cout << "Joystick call back axes" << raw_axes_ << std::endl;

  for (double x : raw_axes_)
  {
    RCLCPP_INFO(node_->get_logger(), "Joystick call back axes %f", x);
  }
  // std::cout << "Joystick call back buttons" << buttons_ << std::endl;
  for (bool x : buttons_)
  {
    RCLCPP_INFO(node_->get_logger(), "Joystick call back buttons %d", x);
  }
  // Process axes
  // for (int i = 0; i < num_axes; ++i)
  // {
  //   raw_axes_[i] = applyDeadZone(static_cast<double>(msg->axes[i]));
  //   fireAxisCallbacks(i, raw_axes_[i]);
  // }

  // // Process buttons + edge detection
  // for (int i = 0; i < num_buttons; ++i)
  // {
  //   buttons_[i] = (msg->buttons[i] == 1);
  //   bool prev = (i < static_cast<int>(prev_buttons_.size())) ? prev_buttons_[i] : false;
  //   fireButtonCallbacks(i, buttons_[i], prev);
  // }

  // // Log deadman transitions
  // const bool dm_held = (config_.deadman_button < 0) ||
  //                      getButton(config_.deadman_button);
  // if (dm_held && !deadman_active_)
  //   RCLCPP_INFO(node_->get_logger(), "JoystickHandler: deadman engaged — drive enabled");
  // else if (!dm_held && deadman_active_)
  //   RCLCPP_WARN(node_->get_logger(), "JoystickHandler: deadman released — stopping robot");

  // deadman_active_ = dm_held;
}