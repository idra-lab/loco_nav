// Publishes the borders of the map on /map_borders (geometry_msgs/Polygon) at 5 Hz
#include <chrono>
#include <memory>
#include <string>

#include "geometry_msgs/msg/polygon.hpp"
#include "map_pkg/utilities.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class BordersPublisher : public rclcpp::Node
{
public:
  BordersPublisher() : Node("send_borders")
  {
    map_name_ = declare_parameter<std::string>("map", "hexagon");
    dx_ = declare_parameter<double>("dx", 5.0);
    dy_ = declare_parameter<double>("dy", 5.0);

    if (map_name_ != "hexagon" && map_name_ != "rectangle") {
      throw std::runtime_error("Map name " + map_name_ + " not recognized");
    }
    RCLCPP_INFO(get_logger(), "Map name: %s dx: %f dy: %f", map_name_.c_str(), dx_, dy_);

    pub_ = create_publisher<geometry_msgs::msg::Polygon>("/map_borders", latched_qos());
    timer_ = create_wall_timer(200ms, [this]() { publish(); });
  }

private:
  void publish()
  {
    geometry_msgs::msg::Polygon pol = (map_name_ == "hexagon") ? create_hexagon(dx_) : create_rectangle(dx_, dy_);
    pub_->publish(pol);
  }

  std::string map_name_;
  double dx_, dy_;
  rclcpp::Publisher<geometry_msgs::msg::Polygon>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BordersPublisher>());
  rclcpp::shutdown();
  return 0;
}
