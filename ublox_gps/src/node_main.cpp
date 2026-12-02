#include <memory>

#include <rclcpp/rclcpp.hpp>

#include <ublox_gps/node.hpp>

int main(int argc, char** argv) {
  // Force flush of the stdout buffer.
  setvbuf(stdout, nullptr, _IONBF, BUFSIZ);

  rclcpp::init(argc, argv);

  // When the receiver is lost (e.g. it drops off the USB bus) rebuild the node,
  // which reopens the port and configures the receiver again, in this process
  while (rclcpp::ok()) {
    auto node = std::make_shared<ublox_node::UbloxNode>(rclcpp::NodeOptions());
    std::shared_future<void> io_failure = node->ioFailure();
    {
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(node);
      executor.spin_until_future_complete(io_failure);
    }
    try {
      if (io_failure.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        io_failure.get();
      }
    } catch (const ublox_node::UbloxIoError& e) {
      RCLCPP_ERROR(node->get_logger(), "%s. Restarting the node", e.what());
    }
  }

  rclcpp::shutdown();

  return 0;
}
