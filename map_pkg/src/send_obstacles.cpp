// Publishes the obstacles on /obstacles (obstacles_msgs/ObstacleArrayMsg) at 5 Hz
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point32.hpp"
#include "geometry_msgs/msg/polygon.hpp"
#include "map_pkg/utilities.hpp"
#include "obstacles_msgs/msg/obstacle_array_msg.hpp"
#include "obstacles_msgs/msg/obstacle_msg.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class ObstaclesPublisher : public rclcpp::Node
{
public:
  ObstaclesPublisher() : Node("send_obstacles")
  {
    declare_parameter<int>("n_obstacles", 3);
    declare_parameter<bool>("no_cylinders", false);
    declare_parameter<bool>("no_boxes", false);
    declare_parameter<double>("min_size", 0.5);
    declare_parameter<double>("max_size", 1.5);
    auto vect_type = declare_parameter<std::vector<std::string>>("vect_type", std::vector<std::string>{});
    auto vect_x = declare_parameter<std::vector<double>>("vect_x", std::vector<double>{});
    auto vect_y = declare_parameter<std::vector<double>>("vect_y", std::vector<double>{});
    auto vect_yaw = declare_parameter<std::vector<double>>("vect_yaw", std::vector<double>{});
    auto vect_dim_x = declare_parameter<std::vector<double>>("vect_dim_x", std::vector<double>{});
    auto vect_dim_y = declare_parameter<std::vector<double>>("vect_dim_y", std::vector<double>{});

    RCLCPP_INFO(get_logger(), "vect_type: %s", to_string(vect_type).c_str());
    RCLCPP_INFO(get_logger(), "vect_x: %s", to_string(vect_x).c_str());
    RCLCPP_INFO(get_logger(), "vect_y: %s", to_string(vect_y).c_str());
    RCLCPP_INFO(get_logger(), "vect_yaw: %s", to_string(vect_yaw).c_str());
    RCLCPP_INFO(get_logger(), "vect_dim_x: %s", to_string(vect_dim_x).c_str());
    RCLCPP_INFO(get_logger(), "vect_dim_y: %s", to_string(vect_dim_y).c_str());

    if (!equal_sizes({vect_type.size(), vect_x.size(), vect_y.size(), vect_yaw.size(), vect_dim_x.size(),
                      vect_dim_y.size()})) {
      throw std::runtime_error("The number of elements in the vectors type, x, y, yaw and dimensions must be the same.");
    }

    for (size_t i = 0; i < vect_type.size(); ++i) {
      Obstacle obs;
      obs.x = vect_x[i];
      obs.y = vect_y[i];
      if (vect_type[i] == "cylinder") {
        obs.radius = vect_dim_x[i];
        obs.dx = obs.dy = obs.yaw = 0.0;
        obs.type = OBSTACLE_TYPE::CYLINDER;
      } else if (vect_type[i] == "box") {
        obs.radius = 0.0;
        obs.dx = vect_dim_x[i];
        obs.dy = vect_dim_y[i];
        obs.yaw = vect_yaw[i];
        obs.type = OBSTACLE_TYPE::BOX;
      } else {
        throw std::runtime_error("Type " + vect_type[i] + " is not valid. It must be either cylinder or box.");
      }
      obstacles_.push_back(obs);
    }

    pub_ = create_publisher<obstacles_msgs::msg::ObstacleArrayMsg>("/obstacles", latched_qos());
    timer_ = create_wall_timer(200ms, [this]() { publish(); });
  }

private:
  void publish()
  {
    obstacles_msgs::msg::ObstacleArrayMsg msg;
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    for (const auto& o : obstacles_) {
      obstacles_msgs::msg::ObstacleMsg obs;
      if (o.type == OBSTACLE_TYPE::CYLINDER) {
        geometry_msgs::msg::Point32 point;
        point.x = static_cast<float>(o.x);
        point.y = static_cast<float>(o.y);
        point.z = 0.0f;
        obs.polygon.points.push_back(point);
        obs.radius = o.radius;
      } else {
        obs.polygon = create_rectangle(o.dx, o.dy, o.x, o.y, o.yaw);
      }
      msg.obstacles.push_back(obs);
    }
    pub_->publish(msg);
  }

  std::vector<Obstacle> obstacles_;
  rclcpp::Publisher<obstacles_msgs::msg::ObstacleArrayMsg>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstaclesPublisher>());
  rclcpp::shutdown();
  return 0;
}
