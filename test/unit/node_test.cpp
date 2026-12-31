/**
 * @file node_test.cpp
 * @brief The node without MVN, and with one kind of datagram that the test sends itself.
 */

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "xsens_mvn_client_ros2/xsens_mvn_node.hpp"
#include <lifecycle_msgs/msg/state.hpp>

namespace xsens_mvn_client_ros2
{
namespace
{

using lifecycle_msgs::msg::State;
using Trigger = std_srvs::srv::Trigger;

/** @brief A port of this process: a real MVN could send to the usual one. */
int ownPort()
{
  return 30000 + getpid() % 10000;
}

/**
 * @brief Makes the node.
 * @param changes Parameters with another value than their default.
 * @return The node.
 */
std::shared_ptr<XsensMvnNode> makeNode(std::vector<rclcpp::Parameter> changes = {})
{
  changes.emplace_back("port", ownPort());
  changes.emplace_back("connect_timeout", 0.5);
  return std::make_shared<XsensMvnNode>(
    rclcpp::NodeOptions().parameter_overrides(std::move(changes)).use_global_arguments(false));
}

/** @brief Sends the center of mass of a person 1 m above the floor, 100 times per second. */
class Sender
{
public:
  Sender() : thread_([this] { run(); }) {}
  ~Sender()
  {
    is_ending_ = true;
    thread_.join();
  }
  Sender(const Sender &) = delete;
  Sender & operator=(const Sender &) = delete;
  Sender(Sender &&) = delete;
  Sender & operator=(Sender &&) = delete;

private:
  /** @brief The thread. */
  void run()
  {
    const int socket = ::socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in to{};
    to.sin_family = AF_INET;
    to.sin_port = htons(static_cast<std::uint16_t>(ownPort()));
    to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    std::array<std::uint8_t, 36> bytes{'M', 'X', 'T', 'P', '2', '4', 0, 0, 0, 0, 0x80, 1};
    bytes[32] = 0x3F; /* 1.0 as z */
    bytes[33] = 0x80;
    for (std::uint8_t i = 1; !is_ending_; ++i) {
      bytes[9] = i; /* the counter */
      ::sendto(
        socket, bytes.data(), bytes.size(), 0, reinterpret_cast<const sockaddr *>(&to), sizeof(to));
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ::close(socket);
  }

  std::atomic<bool> is_ending_{false}; /**< the thread must end */
  std::thread thread_;                 /**< sends */
};

/** @brief The parameters with which the center of mass is enough. */
std::vector<rclcpp::Parameter> onlyCenter()
{
  return {{"publish_segments", false}, {"publish_joint_states", false}};
}

TEST(NodeTest, ConfigureFailsWithoutMvnAndCanBeTriedAgain)
{
  const auto node = makeNode();
  for (int i = 0; i < 2; ++i) {
    EXPECT_EQ(node->configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(node->count_publishers("/xsens_mvn/segments"), 0U) << "no data, no topic";
  }
  EXPECT_EQ(node->shutdown().id(), State::PRIMARY_STATE_FINALIZED);
}

TEST(NodeTest, WhatMvnDoesNotSendEndsConfigure)
{
  const Sender sender;
  EXPECT_EQ(makeNode()->configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST(NodeTest, TheStepsTurnTheDataOnAndOff)
{
  const Sender sender;
  const auto node = makeNode(onlyCenter());
  const auto listener = std::make_shared<rclcpp::Node>("listener");
  int count = 0;
  double height = 0.0;
  const auto subscription = listener->create_subscription<human_msgs::msg::CenterOfMass>(
    "/xsens_mvn/center_of_mass", 10, [&](const human_msgs::msg::CenterOfMass & msg) {
      ++count;
      height = msg.position.z;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(listener);
  const auto spin = [&executor](std::chrono::milliseconds time) {
    const auto end = std::chrono::steady_clock::now() + time;
    while (std::chrono::steady_clock::now() < end) {
      executor.spin_some(std::chrono::milliseconds(10));
    }
  };

  for (int i = 0; i < 2; ++i) { /* and all of it once more */
    ASSERT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
    EXPECT_FALSE(node->set_parameter({"port", 9764}).successful) << "only configure reads it";
    count = 0;
    spin(std::chrono::milliseconds(300));
    EXPECT_EQ(count, 0) << "no data before activate";
    ASSERT_EQ(node->activate().id(), State::PRIMARY_STATE_ACTIVE);
    spin(std::chrono::milliseconds(1000));
    EXPECT_GT(count, 20);
    EXPECT_EQ(height, 1.0);
    ASSERT_EQ(node->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
    spin(std::chrono::milliseconds(100));
    count = 0;
    spin(std::chrono::milliseconds(200));
    EXPECT_EQ(count, 0) << "no data after deactivate";
    ASSERT_EQ(node->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_TRUE(node->set_parameter({"low_data", 0.5}).successful);
  }
}

TEST(NodeTest, AWrongValueIsRefused)
{
  EXPECT_ANY_THROW(makeNode({{"character", 256}}));
  EXPECT_ANY_THROW(makeNode({{"magnetic_unit", 1}})) << "a number without its decimal point";
  EXPECT_ANY_THROW(makeNode({{"frame", ""}}));
  const auto node = makeNode();
  EXPECT_FALSE(node->set_parameter({"low_data", 1.5}).successful);
  EXPECT_EQ(node->get_parameter("low_data").as_double(), 0.8);
}

TEST(NodeTest, TheTriggerSaysWhatIsMissing)
{
  const auto node = makeNode();
  const auto caller = std::make_shared<rclcpp::Node>("caller");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(caller);
  const auto client = caller->create_client<Trigger>("/xsens_mvn/send_trigger");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
  auto answer = client->async_send_request(std::make_shared<Trigger::Request>());
  ASSERT_EQ(
    executor.spin_until_future_complete(answer, std::chrono::seconds(5)),
    rclcpp::FutureReturnCode::SUCCESS);
  const auto response = answer.get();
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "There is no connection to MVN.");
}

}  // namespace
}  // namespace xsens_mvn_client_ros2

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
