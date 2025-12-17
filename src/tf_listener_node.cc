#include <memory>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/exceptions.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class TfListenerNode : public rclcpp::Node
{
public:
  TfListenerNode()
  : Node("tf_listener_node"),
    buffer_(this->get_clock()),
    tf_listener_(std::make_shared<tf2_ros::TransformListener>(buffer_))
  {
    aruco_subscription_ = this->create_subscription<std_msgs::msg::String>(
      "aruco_ids", 10, std::bind(&TfListenerNode::aruco_callback, this, std::placeholders::_1));
  }

private:
  void aruco_callback(const std_msgs::msg::String::SharedPtr msg)
  {
    RCLCPP_INFO(this->get_logger(), "ArUco detected: '%s'", msg->data.c_str());
    
    try
    {
      auto transform = buffer_.lookupTransform("map", "base_link", tf2::TimePointZero);
      const auto & t = transform.transform.translation;
      const auto & r = transform.transform.rotation;
      RCLCPP_INFO(this->get_logger(),
                  "TF map->base_link: translation (%.3f, %.3f, %.3f), rotation (%.3f, %.3f, %.3f, %.3f)",
                  t.x, t.y, t.z, r.x, r.y, r.z, r.w);
    }
    catch (const tf2::TransformException & ex)
    {
      RCLCPP_WARN(this->get_logger(),
                  "Could not get map->base_link transform: %s", ex.what());
    }
  }

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr aruco_subscription_;
  tf2_ros::Buffer buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TfListenerNode>());
  rclcpp::shutdown();
  return 0;
}
