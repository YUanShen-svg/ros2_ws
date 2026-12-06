#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "turtlesim/msg/pose.hpp"

class TurtleTfBroadcaster : public rclcpp::Node
{
public:
  TurtleTfBroadcaster()
  : Node("turtle_tf_broadcaster"), broadcaster_(this)
  {
    // 参数化：要广播 TF 的两只乌龟名字，默认 turtle1 / turtle2，
    // 由 launch 传入实际名字（本 demo 里第二只是 robotz）。
    this->declare_parameter<std::string>("turtle1_name", "turtle1");
    this->declare_parameter<std::string>("turtle2_name", "turtle2");

    const std::string name1 = this->get_parameter("turtle1_name").as_string();
    const std::string name2 = this->get_parameter("turtle2_name").as_string();

    turtle1_pose_ = create_subscription<turtlesim::msg::Pose>(
      "/" + name1 + "/pose", 10,
      [this, name1](const turtlesim::msg::Pose & pose) {
        broadcast_pose(pose, name1);
      });

    turtle2_pose_ = create_subscription<turtlesim::msg::Pose>(
      "/" + name2 + "/pose", 10,
      [this, name2](const turtlesim::msg::Pose & pose) {
        broadcast_pose(pose, name2);
      });

    RCLCPP_INFO(this->get_logger(), "Broadcasting TF for '%s' and '%s'",
      name1.c_str(), name2.c_str());
  }

private:
  void broadcast_pose(const turtlesim::msg::Pose & pose, const std::string & name)
  {
    geometry_msgs::msg::TransformStamped t;

    t.header.stamp = this->get_clock()->now();
    t.header.frame_id = "world";
    t.child_frame_id = name;

    t.transform.translation.x = pose.x;
    t.transform.translation.y = pose.y;
    t.transform.translation.z = 0.0;

    t.transform.rotation.x = 0.0;
    t.transform.rotation.y = 0.0;
    t.transform.rotation.z = std::sin(pose.theta / 2.0);
    t.transform.rotation.w = std::cos(pose.theta / 2.0);

    broadcaster_.sendTransform(t);
  }

  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr turtle1_pose_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr turtle2_pose_;
  tf2_ros::TransformBroadcaster broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TurtleTfBroadcaster>());
  rclcpp::shutdown();
  return 0;
}

