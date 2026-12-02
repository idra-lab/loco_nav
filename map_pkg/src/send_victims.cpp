// Publishes the victims on /victims (obstacles_msgs/ObstacleArrayMsg) and their markers on /markers/victims
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point32.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "map_pkg/utilities.hpp"
#include "obstacles_msgs/msg/obstacle_array_msg.hpp"
#include "obstacles_msgs/msg/obstacle_msg.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using namespace std::chrono_literals;

class VictimPublisher : public rclcpp::Node
{
public:
  VictimPublisher() : Node("send_victims")
  {
    declare_parameter<bool>("victims_activated", true);
    declare_parameter<int>("victims_timeout", 0);
    max_weight_ = declare_parameter<double>("max_weight", 100.0);
    min_weight_ = declare_parameter<double>("min_weight", 1.0);
    vect_x_ = declare_parameter<std::vector<double>>("vect_x", std::vector<double>{});
    vect_y_ = declare_parameter<std::vector<double>>("vect_y", std::vector<double>{});
    vect_weight_ = declare_parameter<std::vector<double>>("vect_weight", std::vector<double>{});

    RCLCPP_INFO(get_logger(), "max_weight: %f min_weight: %f", max_weight_, min_weight_);
    RCLCPP_INFO(get_logger(), "vect_x: %s", to_string(vect_x_).c_str());
    RCLCPP_INFO(get_logger(), "vect_y: %s", to_string(vect_y_).c_str());
    RCLCPP_INFO(get_logger(), "vect_weight: %s", to_string(vect_weight_).c_str());

    if (!equal_sizes({vect_x_.size(), vect_y_.size(), vect_weight_.size()})) {
      throw std::runtime_error("vect_x, vect_y and vect_weight must have the same size.");
    }

    victims_pub_ = create_publisher<obstacles_msgs::msg::ObstacleArrayMsg>("/victims", latched_qos());
    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/markers/victims", latched_qos());
    timer_ = create_wall_timer(200ms, [this]() { publish(); });
  }

private:
  void publish()
  {
    obstacles_msgs::msg::ObstacleArrayMsg msg;
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    visualization_msgs::msg::MarkerArray markers;

    for (size_t i = 0; i < vect_x_.size(); ++i) {
      Victim vict(vect_x_[i], vect_y_[i], vect_weight_[i]);
      obstacles_msgs::msg::ObstacleMsg obs;
      geometry_msgs::msg::Point32 point;
      point.x = static_cast<float>(vict.x);
      point.y = static_cast<float>(vict.y);
      point.z = 0.0f;
      obs.polygon.points.push_back(point);
      obs.radius = vict.radius;
      msg.obstacles.push_back(obs);

      geometry_msgs::msg::Pose pose;
      pose.position.x = point.x;
      pose.position.y = point.y;
      pose.position.z = 0.0;
      pose.orientation.w = 1.0;

      visualization_msgs::msg::Marker pos_marker;
      pos_marker.header = msg.header;
      pos_marker.ns = "victims";
      pos_marker.id = static_cast<int>(i);
      pos_marker.action = visualization_msgs::msg::Marker::ADD;
      pos_marker.type = visualization_msgs::msg::Marker::CYLINDER;
      pos_marker.pose = pose;
      pos_marker.scale.x = vict.radius / max_weight_;
      pos_marker.scale.y = vict.radius / max_weight_;
      pos_marker.scale.z = 0.1;
      pos_marker.color.a = 0.5;
      pos_marker.color.b = 1.0;
      markers.markers.push_back(pos_marker);

      visualization_msgs::msg::Marker weight_marker;
      weight_marker.header = msg.header;
      weight_marker.ns = "victims_weight";
      weight_marker.id = static_cast<int>(i);
      weight_marker.action = visualization_msgs::msg::Marker::ADD;
      weight_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      weight_marker.pose = pose;
      weight_marker.scale.z = 0.9;
      weight_marker.color.a = 1.0;
      weight_marker.color.r = 1.0;
      weight_marker.color.g = 0.5;
      weight_marker.color.b = 1.0;
      weight_marker.text = std::to_string(static_cast<int>(vict.radius));
      markers.markers.push_back(weight_marker);
    }
    victims_pub_->publish(msg);
    markers_pub_->publish(markers);
  }

  double max_weight_, min_weight_;
  std::vector<double> vect_x_, vect_y_, vect_weight_;
  rclcpp::Publisher<obstacles_msgs::msg::ObstacleArrayMsg>::SharedPtr victims_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VictimPublisher>());
  rclcpp::shutdown();
  return 0;
}
