// Adapted for ROS 2 Lyrical, XT32 and D455 by wee733, 2026-12-16.
#include "LIVMapper.h"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  cv::setNumThreads(2);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("fast_livo", options);
  LIVMapper mapper(node);
  mapper.initializeSubscribersAndPublishers();
  mapper.run(node);
  rclcpp::shutdown();
  return 0;
}
