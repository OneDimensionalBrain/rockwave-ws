#include <chrono>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_ros/transform_broadcaster.h"

using namespace std::chrono_literals;

class SimDrive : public rclcpp::Node
{
public:
  SimDrive() : Node("sim_drive")
  {
    wheel_radius_ = declare_parameter("wheel_radius", 0.05);
    wheel_sep_    = declare_parameter("wheel_separation", 0.44);

    sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](geometry_msgs::msg::Twist::SharedPtr m) {
        v_ = m->linear.x;
        w_ = m->angular.z;
        last_cmd_ = now();
      });
    js_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    last_update_ = now();
    timer_ = create_wall_timer(20ms, [this] { update(); });   // 50 Hz
  }

private:
  void update()
  {
    auto t = now();
    double dt = (t - last_update_).seconds();
    last_update_ = t;

    // stop if commands go quiet (safety, like a real motor driver)
    if ((t - last_cmd_).seconds() > 0.5) { v_ = 0.0; w_ = 0.0; }

    // pose integration
    x_   += v_ * std::cos(yaw_) * dt;
    y_   += v_ * std::sin(yaw_) * dt;
    yaw_ += w_ * dt;

    // wheel speeds (rad/s)
    double vl = (v_ - w_ * wheel_sep_ / 2.0) / wheel_radius_;
    double vr = (v_ + w_ * wheel_sep_ / 2.0) / wheel_radius_;
    // joint axis is +Y, so rolling forward is a NEGATIVE rotation about Y
    left_  -= vl * dt;
    right_ -= vr * dt;

    sensor_msgs::msg::JointState js;
    js.header.stamp = t;
    js.name = {"left_wheel_joint", "right_wheel_joint"};
    js.position = {left_, right_};
    js_pub_->publish(js);

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = t;
    tf.header.frame_id = "odom";
    tf.child_frame_id = "base_link";
    tf.transform.translation.x = x_;
    tf.transform.translation.y = y_;
    tf.transform.rotation.z = std::sin(yaw_ / 2.0);
    tf.transform.rotation.w = std::cos(yaw_ / 2.0);
    tf_->sendTransform(tf);
  }

  double wheel_radius_, wheel_sep_;
  double v_{0}, w_{0}, x_{0}, y_{0}, yaw_{0}, left_{0}, right_{0};
  rclcpp::Time last_cmd_{0, 0, RCL_ROS_TIME}, last_update_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimDrive>());
  rclcpp::shutdown();
}
