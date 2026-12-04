// Supplied C++ counterpart to the Python subscriber; no student changes required.
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

class HomeworkSubscriber : public rclcpp::Node {
public:
  HomeworkSubscriber() : Node("homework_cpp_subscriber") {
    subscription_ = create_subscription<std_msgs::msg::String>(
      "/homework/status", 10,
      [this](std_msgs::msg::String::ConstSharedPtr message) {
        RCLCPP_INFO(get_logger(), "Received: %s", message->data.c_str());
      });
  }
private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HomeworkSubscriber>());
  rclcpp::shutdown();
  return 0;
}
