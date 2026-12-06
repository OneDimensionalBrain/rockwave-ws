#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
// #include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;

/* This example creates a subclass of Node and uses std::bind() to register a
* member function as a callback from the timer. */

class diffDrive : public rclcpp::Node
{
  public:
    diffDrive()
    : Node("cmd_vel_tester"), count_(0)
    {
      publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
      timer_ = this->create_wall_timer(
      100ms, std::bind(&diffDrive::timer_callback, this));
    }

    // todo: Should probably make it a subscriber/publisher or action node
    // and make it accept inputs from user. This code is trash ready.
    // Must add v_right and v_left and calculate wheel speed. Angles should
    // be used in the process of calculation i think. Now that I think
    // about it, v_right and v_left should either be subnodes and publish
    // data to the DC motor driver, or separate subscriber nodes?

  private:
    void timer_callback()
    {
      auto msg = geometry_msgs::msg::Twist();
      msg.linear.x = 0.2;
      msg.linear.y = 0.0;
      msg.linear.z = 0.0;

      msg.angular.x = 0.0;
      msg.angular.y = 0.0;
      msg.angular.z = 0.0;

      publisher_->publish(msg);
    }
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
    size_t count_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<diffDrive>());
  rclcpp::shutdown();
  return 0;
}
