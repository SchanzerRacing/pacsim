#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "pacsim/pacsim_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<pacsim::PacSimNode>();
    auto completion = node->completion();
    rclcpp::spin_until_future_complete(node, completion);

    node->writeReport();
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("pacsim_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
