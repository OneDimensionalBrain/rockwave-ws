#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
// #include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using namespace std::chrono_literals;

/* This example creates a subclass of Node and uses std::bind() to register a
* member function as a callback from the timer. */

class laserScan : public rclcpp::Node
{
  public:
    laserScan()
    : Node("laser_tester"), count_(0)
    {
      publisher_ = this->create_publisher<sensor_msgs::msg::LaserScan>("scan", 10);
      timer_ = this->create_wall_timer(
      100ms, std::bind(&laserScan::timer_callback, this));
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
        constexpr int N = 360;
        constexpr float two_pi = 6.2831853f;
        auto msg = sensor_msgs::msg::LaserScan();

        msg.header.stamp = now();
        msg.header.frame_id = "laser_link";

        msg.angle_min = 0.0f;
        msg.angle_increment = two_pi / N;
        msg.angle_max = two_pi - msg.angle_increment;

        msg.range_min = 0.02f;
        msg.range_max = 15.0f;

        msg.scan_time = 0.1f;
        msg.time_increment = msg.scan_time / N;

        msg.ranges.resize(N);
        for (int i = 0; i < N; i++) {
            float a = msg.angle_min + i * msg.angle_increment;
            float m = std::max(std::fabs(std::cos(a)), std::fabs(std::sin(a)));
            msg.ranges[i] = 3.0f / m; // distance to a square wall
        }
        publisher_->publish(msg);
    }

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;
    size_t count_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<laserScan>());
  rclcpp::shutdown();
  return 0;
}
