#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class TurtleFollower : public rclcpp::Node
{
public:
  TurtleFollower()
  : Node("turtle_follower"), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_)
  {
    // 参数化：leader 是被跟随的目标，follower 是被本节点驱动的乌龟。
    this->declare_parameter<std::string>("leader_name", "turtle1");
    this->declare_parameter<std::string>("follower_name", "turtle2");
    leader_name_ = this->get_parameter("leader_name").as_string();
    follower_name_ = this->get_parameter("follower_name").as_string();

    cmd_vel_ = create_publisher<geometry_msgs::msg::Twist>(
      "/" + follower_name_ + "/cmd_vel", 10);
    timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      [this]() {control_loop();});

    RCLCPP_INFO(this->get_logger(), "Follower '%s' chasing leader '%s'",
      follower_name_.c_str(), leader_name_.c_str());
  }

private:
  void control_loop()
  {
    geometry_msgs::msg::TransformStamped t;

    try {
      t = tf_buffer_.lookupTransform(follower_name_, leader_name_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "Could not transform %s to %s: %s",
        leader_name_.c_str(), follower_name_.c_str(), ex.what());
      return;
    }

    const double x = t.transform.translation.x;
    const double y = t.transform.translation.y;
    const double distance = std::sqrt(x * x + y * y);
    const double angle = std::atan2(y, x);

    geometry_msgs::msg::Twist cmd;

    if (distance < TARGET_DISTANCE && std::fabs(angle) < MAX_PRECISION) {
      cmd.linear.x = 0.0;
      cmd.angular.z = 0.0;
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Arrived: distance=%.3f, angle=%.3f", distance, angle);
    } else if (std::fabs(angle) > MAX_PRECISION) {
      cmd.linear.x = 0.0;
      cmd.angular.z = (angle > 0.0) ? ANGULAR_SPEED : -ANGULAR_SPEED;
    } else {
      cmd.linear.x = LINEAR_SPEED;
      cmd.angular.z = 0.0;
    }

    cmd_vel_->publish(cmd);
  }

  static constexpr double TARGET_DISTANCE = 0.8;
  static constexpr double MAX_PRECISION = 0.05;
  static constexpr double LINEAR_SPEED = 1.0;
  static constexpr double ANGULAR_SPEED = 1.0;

  std::string leader_name_;
  std::string follower_name_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TurtleFollower>());
  rclcpp::shutdown();
  return 0;
}
