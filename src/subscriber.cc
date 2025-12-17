#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using std::placeholders::_1;

// subscribes to the aruco detector and the slam toolkit localizer so it out puts the robot's x,y position to a file
class ArucoSubscriber : public rclcpp::Node
{
  public:
    ArucoSubscriber()
    : Node("aruco_subscriber")
    {
      subscription_ = this->create_subscription<std_msgs::msg::String>(
        "aruco_ids", 10, std::bind(&ArucoSubscriber::topic_callback, this, _1));
    }

  private:
    void topic_callback(const std_msgs::msg::String & msg) const
    {
      RCLCPP_INFO(this->get_logger(), "I heard: '%s'", msg.data.c_str());
    }

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArucoSubscriber>());
  rclcpp::shutdown();
  return 0;
}