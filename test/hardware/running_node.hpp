/**
 * @file running_node.hpp
 * @brief Runs the node with MVN, and uses it as another program does: through its
 * services and topics.
 */

#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "xsens_mvn_client_ros2/xsens_mvn_node.hpp"
#include <lifecycle_msgs/msg/transition.hpp>
#include <lifecycle_msgs/srv/change_state.hpp>

namespace xsens_mvn_client_ros2::test
{

/** @brief The node on a thread of its own, and a second node that talks to it. */
class RunningNode
{
public:
  using Transition = lifecycle_msgs::msg::Transition; /**< the names of the steps */

  RunningNode()
  {
    node_executor_.add_node(node->get_node_base_interface());
    executor_.add_node(user_);
    thread_ = std::thread([this] { node_executor_.spin(); });
  }

  /** @brief Stops to listen. */
  ~RunningNode()
  {
    node_executor_.cancel();
    thread_.join();
  }

  RunningNode(const RunningNode &) = delete;
  RunningNode & operator=(const RunningNode &) = delete;
  RunningNode(RunningNode &&) = delete;
  RunningNode & operator=(RunningNode &&) = delete;

  /**
   * @brief Calls a service of the node, and waits for the answer.
   * @param name Its name, as "send_trigger".
   * @param request What to ask.
   * @return The answer, or nothing after 60 s.
   */
  template <typename Service>
  typename Service::Response::SharedPtr call(
    const std::string & name, const typename Service::Request::SharedPtr & request =
                                std::make_shared<typename Service::Request>())
  {
    const auto client = user_->create_client<Service>(topicOf(name));
    if (!client->wait_for_service(std::chrono::seconds(5))) {
      return nullptr;
    }
    auto answer = client->async_send_request(request);
    const auto code = executor_.spin_until_future_complete(answer, std::chrono::seconds(60));
    return code == rclcpp::FutureReturnCode::SUCCESS ? answer.get() : nullptr;
  }

  /**
   * @brief Does steps of the lifecycle, one after the other.
   * @param steps Their numbers, see Transition.
   * @return False when one has failed: the log says why.
   */
  bool change(const std::vector<std::uint8_t> & steps)
  {
    for (const std::uint8_t step : steps) {
      using ChangeState = lifecycle_msgs::srv::ChangeState;
      const auto request = std::make_shared<ChangeState::Request>();
      request->transition.id = step;
      const auto answer = call<ChangeState>("change_state", request);
      if (!answer || !answer->success) {
        return false;
      }
    }
    return true;
  }

  /**
   * @brief Listens to a topic, while this class waits in listen() or call().
   * @param topic Its name, as "segments", or with a / at the start for one of all nodes.
   * @param callback Gets each message.
   * @return Keep it as long as you want to listen.
   */
  template <typename Message, typename Callback>
  [[nodiscard]] typename rclcpp::Subscription<Message>::SharedPtr subscribe(
    const std::string & topic, Callback callback)
  {
    const std::string name = topic.front() == '/' ? topic : topicOf(topic);
    return user_->create_subscription<Message>(name, rclcpp::QoS(100), callback);
  }

  /**
   * @brief Waits, and gives out what comes meanwhile.
   * @param duration How long.
   */
  void listen(std::chrono::milliseconds duration)
  {
    const auto until = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < until) {
      executor_.spin_once(std::chrono::milliseconds(10));
    }
  }

  /**
   * @brief Collects the messages of a topic.
   * @param topic Its name, see subscribe().
   * @param duration How long.
   * @return The messages.
   */
  template <typename Message>
  std::vector<Message> collect(const std::string & topic, std::chrono::milliseconds duration)
  {
    std::vector<Message> messages;
    bool is_on = false;
    const auto subscription = subscribe<Message>(topic, [&](const Message & message) {
      if (is_on) {
        messages.push_back(message);
      }
    });
    listen(std::chrono::milliseconds(500)); /* until the two have found each other */
    is_on = true;
    listen(duration);
    return messages;
  }

  /**
   * @brief Reads a parameter of the node.
   * @param name Its name.
   * @return Its value.
   */
  template <typename Value>
  Value parameter(const std::string & name) const
  {
    return node->get_parameter(name).get_value<Value>();
  }

  const std::shared_ptr<XsensMvnNode> node =
    std::make_shared<XsensMvnNode>(rclcpp::NodeOptions()); /**< the node that is tested */

private:
  /**
   * @brief Finds the full name of a topic or service of the node.
   * @param name The name after the one of the node.
   * @return The full name.
   */
  [[nodiscard]] std::string topicOf(const std::string & name) const
  {
    return std::string(node->get_fully_qualified_name()) + "/" + name;
  }

  std::shared_ptr<rclcpp::Node> user_ = std::make_shared<rclcpp::Node>("test_user");
  rclcpp::executors::SingleThreadedExecutor node_executor_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
};

}  // namespace xsens_mvn_client_ros2::test
