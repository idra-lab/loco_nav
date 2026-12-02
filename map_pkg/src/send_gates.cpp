// Publishes the gates (goal poses) on /gates (geometry_msgs/PoseArray) at 5 Hz
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "map_pkg/utilities.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"

using namespace std::chrono_literals;

class GatesPublisher : public rclcpp::Node
{
public:
  GatesPublisher() : Node("send_gates")
  {
    map_name_ = declare_parameter<std::string>("map", "hexagon");
    declare_parameter<double>("dx", 10.0);
    declare_parameter<double>("dy", 10.0);
    x_ = declare_parameter<std::vector<double>>("x", std::vector<double>{});
    y_ = declare_parameter<std::vector<double>>("y", std::vector<double>{});
    th_ = declare_parameter<std::vector<double>>("yaw", std::vector<double>{});

    if (map_name_ != "hexagon" && map_name_ != "rectangle") {
      throw std::runtime_error("Map parameter must be either hexagon or rectangle.");
    }
    if (x_.size() != y_.size() || x_.size() != th_.size()) {
      throw std::runtime_error("The number of x, y, and yaw must be the same.");
    }
    for (size_t i = 0; i < x_.size(); ++i) {
      RCLCPP_INFO(get_logger(), "Gate %zu: x=%f, y=%f, th=%f", i, x_[i], y_[i], th_[i]);
    }

    pub_ = create_publisher<geometry_msgs::msg::PoseArray>("/gates", latched_qos());
    timer_ = create_wall_timer(200ms, [this]() { publish(); });
  }

private:
  void publish()
  {
    geometry_msgs::msg::PoseArray msg;
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    for (size_t i = 0; i < x_.size(); ++i) {
      geometry_msgs::msg::Pose pose;
      pose.position.x = x_[i];
      pose.position.y = y_[i];
      pose.position.z = 0.05;
      tf2::Quaternion q;
      q.setRPY(0, 0, th_[i]);
      pose.orientation.x = q.x();
      pose.orientation.y = q.y();
      pose.orientation.z = q.z();
      pose.orientation.w = q.w();
      msg.poses.push_back(pose);
    }
    pub_->publish(msg);
  }

  std::string map_name_;
  std::vector<double> x_, y_, th_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GatesPublisher>());
  rclcpp::shutdown();
  return 0;
}
