#pragma once

#include <cmath>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

#include "geometry_msgs/msg/polygon.hpp"
#include "map_pkg/obstacle_struct.hpp"
#include "rclcpp/rclcpp.hpp"

// Latched-like QoS: late subscribers (e.g. the planner) immediately receive the last message
inline rclcpp::QoS latched_qos() { return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(); }

inline bool equal_sizes(std::vector<size_t> sizes)
{
  for (size_t i = 0; i + 1 < sizes.size(); i++) {
    for (size_t j = i + 1; j < sizes.size(); j++) {
      if (sizes[i] != sizes[j]) return false;
    }
  }
  return true;
}

template <typename T = double>
inline std::string to_string(std::vector<T> vect)
{
  std::stringstream ss;
  ss << "[";
  for (const auto& v : vect) { ss << v << ", "; }
  ss << "]";
  return ss.str();
}

using Point = std::tuple<double, double>;

std::vector<Point> create_hexagon_v(double dx);
geometry_msgs::msg::Polygon create_hexagon(double dx);
std::vector<Point> create_rectangle_v(double dx, double dy, double x = 0.0, double y = 0.0, double yaw = 0.0);
geometry_msgs::msg::Polygon create_rectangle(double dx, double dy, double x = 0.0, double y = 0.0, double yaw = 0.0);
