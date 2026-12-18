#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <can_msgs/msg/frame.hpp>
#include <rclcpp/rclcpp.hpp>

#include "../src/can_tx_gate.hpp"
#include "robstride_driver/can_transport.hpp"

namespace rs = robstride_driver;
using namespace std::chrono_literals;

namespace
{
class CanTxSerialization : public ::testing::Test
{
protected:
  void SetUp() override
  {
    static std::atomic<unsigned int> sequence{0};
    const auto suffix = std::to_string(sequence.fetch_add(1));
    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr);
    options_.node_name = "can_tx_serialization_transport_" + suffix;
    options_.transmit_topic = "/can_tx_serialization_" + suffix + "/tx";
    options_.receive_topic = "/can_tx_serialization_" + suffix + "/rx";
    options_.motor_count = 1;
    options_.context = context_;
    peer_ = std::make_shared<rclcpp::Node>(
      "can_tx_serialization_peer_" + suffix, rclcpp::NodeOptions().context(context_));
    receive_publisher_ = peer_->create_publisher<can_msgs::msg::Frame>(
      options_.receive_topic, rclcpp::QoS(32).reliable());
    transmit_subscription_ = peer_->create_subscription<can_msgs::msg::Frame>(
      options_.transmit_topic, rclcpp::QoS(32).reliable(),
      [this](can_msgs::msg::Frame::ConstSharedPtr) {++received_;});
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context_;
    peer_executor_ =
      std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    peer_executor_->add_node(peer_);
  }

  void TearDown() override
  {
    peer_executor_.reset();
    transmit_subscription_.reset();
    receive_publisher_.reset();
    peer_.reset();
    if (context_ && context_->is_valid()) {context_->shutdown("test complete");}
    context_.reset();
  }

  bool wait_until(
    const std::function<bool()> & predicate,
    std::chrono::milliseconds timeout = 5s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      peer_executor_->spin_some(5ms);
      if (predicate()) {return true;}
      std::this_thread::sleep_for(1ms);
    }
    peer_executor_->spin_some(5ms);
    return predicate();
  }

  rclcpp::Context::SharedPtr context_;
  rs::CanTransportOptions options_;
  rclcpp::Node::SharedPtr peer_;
  rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr receive_publisher_;
  rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr transmit_subscription_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> peer_executor_;
  std::atomic<unsigned int> received_{0};
};
}  // namespace

// The VESC plugin shares this process and its rmw_zenoh session, so the
// RobStride transmit worker must hold the process-wide gate around publish().
// While the gate is held, no frame may reach the subscriber.
TEST_F(CanTxSerialization, PublishWaitsForTheProcessWideGate)
{
  std::mutex * const gate_mutex = rs::detail::can_tx_publish_mutex();
  if (!gate_mutex) {
    GTEST_SKIP() << "can_tx_serializer is not installed in this workspace";
  }
  rs::CanTransport transport(
    options_, [](can_msgs::msg::Frame::ConstSharedPtr) {});
  transport.start();
  ASSERT_TRUE(transport.wait_for_endpoints(2s));
  transport.enable_active_commands();

  std::unique_lock<std::mutex> gate(*gate_mutex);
  transport.queue_motion_frame(0, rs::Frame{0x02000101, {}});

  const auto deadline = std::chrono::steady_clock::now() + 200ms;
  while (std::chrono::steady_clock::now() < deadline) {
    peer_executor_->spin_some(5ms);
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(received_.load(), 0u)
    << "a /can/tx frame escaped while the process-wide gate was held";
  EXPECT_EQ(transport.metrics().motion_frames_transmitted, 0u);

  gate.unlock();
  EXPECT_TRUE(wait_until([this]() {return received_.load() > 0u;}));
  EXPECT_EQ(transport.metrics().motion_frames_transmitted, 1u);
  transport.stop();
}
