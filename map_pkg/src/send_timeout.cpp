// Publishes the time (s) given to collect the victims on /victims_timeout (latched)
#include <memory>

#include "map_pkg/utilities.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"

class SendTimeout : public rclcpp::Node
{
public:
  SendTimeout() : Node("send_timeout")
  {
    int timeout = declare_parameter<int>("victims_timeout", 0);
    pub_ = create_publisher<std_msgs::msg::Int32>("/victims_timeout", latched_qos());
    std_msgs::msg::Int32 msg;
    msg.data = timeout;
    pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "send_timeout published timeout %d", timeout);
  }

private:
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SendTimeout>());
  rclcpp::shutdown();
  return 0;
}
