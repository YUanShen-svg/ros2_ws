// spawn_robotz.cpp
// 作用：启动时调用 /spawn 服务，生成一只名叫 robotz 的乌龟。
//   - 服务类型：turtlesim/srv/Spawn
//   - 请求：    x=2.0  y=2.0  theta=0.0  name="robotz"
//   - 响应：    name（服务端真正创建的乌龟名）
//   - 成功：打印名字并退出(0)；失败：打印能定位问题的信息并退出(1)
//
// 等价于课堂上手敲的：
//   ros2 service call /spawn turtlesim/srv/Spawn \
//     "{x: 2.0, y: 2.0, theta: 0.0, name: 'robotz'}"
// 只是搬进了 C++ 节点里，供 launch 一键启动。

#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "turtlesim/srv/spawn.hpp"

using namespace std::chrono_literals;

class SpawnRobotz : public rclcpp::Node
{
public:
  SpawnRobotz() : rclcpp::Node("spawn_robotz")
  {
    client_ = create_client<turtlesim::srv::Spawn>("/spawn");
  }

  // 返回值直接当 main 的退出码，launch 日志里能看出成功与否
  int run()
  {
    // ① 等 /spawn 服务上线。
    //    wait_for_service 带超时，避免模拟器没起来时无限卡住。
    if (!client_->wait_for_service(10s)) {
      RCLCPP_ERROR(get_logger(),
        "10 秒内没等到 /spawn 服务，请确认 turtlesim_node 已经启动。");
      return 1;
    }

    // ② 组装请求。名字必须是 robotz——launch 里的 TF 和跟随节点都按这个名字来。
    auto request = std::make_shared<turtlesim::srv::Spawn::Request>();
    request->x = 2.0;
    request->y = 2.0;
    request->theta = 0.0;
    request->name = "robotz";

    RCLCPP_INFO(get_logger(), "正在请求生成乌龟: name='%s' x=%.2f y=%.2f theta=%.2f",
      request->name.c_str(), request->x, request->y, request->theta);

    // ③ 异步发送，再 spin 等结果。异步的好处是等待期间节点还能响应 Ctrl+C。
    auto future = client_->async_send_request(request);

    const auto ret = rclcpp::spin_until_future_complete(shared_from_this(), future, 10s);
    if (ret != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "调用 /spawn 超时或被中断。");
      return 1;
    }

    // ④ 检查响应
    const auto response = future.get();   // shared_ptr<Spawn::Response>
    if (!response || response->name.empty()) {
      RCLCPP_ERROR(get_logger(),
        "生成失败：服务端没有返回名字，模拟器可能拒绝了这次请求。");
      return 1;
    }
    if (response->name != request->name) {
      RCLCPP_WARN(get_logger(),
        "服务端返回的名字是 '%s'，不是请求的 '%s'（可能已有同名乌龟）。",
        response->name.c_str(), request->name.c_str());
      return 1;
    }

    RCLCPP_INFO(get_logger(),
      "生成成功：乌龟名 '%s'，相关话题 /%s/pose 与 /%s/cmd_vel",
      response->name.c_str(), response->name.c_str(), response->name.c_str());
    return 0;
  }

private:
  rclcpp::Client<turtlesim::srv::Spawn>::SharedPtr client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  int code = 1;
  {
    auto node = std::make_shared<SpawnRobotz>();
    code = node->run();
  }   // 单独作用域：先析构 node，再 shutdown，避免节点销毁时 rcl 已失效

  rclcpp::shutdown();
  return code;
}
