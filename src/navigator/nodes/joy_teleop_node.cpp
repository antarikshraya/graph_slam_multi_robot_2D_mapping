#include <rclcpp/rclcpp.hpp>
#include "navigator/utils/wetnjoy.hpp"

// namespace Axis   { constexpr int LEFT_Y = 1, LEFT_X = 0, RIGHT_X = 3; }
// namespace Button { constexpr int LB = 4, RB = 5, START = 7; }

class JoyTeleopNode : public rclcpp::Node
{
public:
    JoyTeleopNode() : Node("joy_teleop_node")
    {
        // my_package::utils::JoystickConfig config;

        // config.joy_topic        = "/joy";
        // config.cmd_vel_topic    = "/cmd_vel";
        // config.dead_zone        = 0.08;
        // config.smoothing_alpha  = 0.25;  // lower = smoother but more lag
        // config.publish_rate_hz  = 50.0;
        // config.deadman_button   = Button::LB;

        // config.axes.linear_x  = Axis::LEFT_Y;
        // config.axes.linear_y  = -1;           // -1 disables strafe (non-holonomic)
        // config.axes.angular_z = Axis::RIGHT_X;

        // config.limits.max_linear_x  = 1.0;   // m/s
        // config.limits.max_angular_z = 1.5;   // rad/s

        // Delay helper construction until the node is owned by a shared_ptr.
        // joy_ = std::make_shared<navigator::Utils::Wetnjoy>(
        //     shared_from_this());

        // joy_->registerButtonPressCallback(Button::START,
        //                                   [this]()
        //                                   { RCLCPP_WARN(get_logger(), "E-STOP triggered!"); });
    }

    void init()
    {
        joy_ = std::make_shared<navigator::Utils::Wetnjoy>(shared_from_this());
    }

private:
    std::shared_ptr<navigator::Utils::Wetnjoy> joy_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<JoyTeleopNode>();
    node->init();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}