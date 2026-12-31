/**
 * @file feature_test.cpp
 * @brief Tests the node with MVN. A recording that MVN plays in a loop is enough.
 *
 *   ros2 run xsens_mvn_client_ros2 feature_test
 *   ros2 run xsens_mvn_client_ros2 feature_test --ros-args --params-file my_mvn.yaml
 *
 * It waits only for what the parameters publish.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "running_node.hpp"
#include <human_msgs/msg/center_of_mass.hpp>
#include <human_msgs/msg/inertial_sensor_array.hpp>
#include <human_msgs/msg/segment_state_array.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace xsens_mvn_client_ros2::test
{
namespace
{

using namespace std::chrono_literals;
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using human_msgs::msg::CenterOfMass;
using human_msgs::msg::InertialSensorArray;
using human_msgs::msg::SegmentStateArray;
using sensor_msgs::msg::JointState;
using std_srvs::srv::Trigger;
using Transition = RunningNode::Transition;

constexpr double kSlowest = 10.0; /**< MVN streams at least so many messages per second [Hz] */

/** @brief The node, connected and active for all tests. */
class FeatureTest : public testing::Test
{
protected:
  /** @brief Connects, and turns the data on. */
  static void SetUpTestSuite()
  {
    running_ = std::make_unique<RunningNode>();
    ASSERT_TRUE(
      running_->change({Transition::TRANSITION_CONFIGURE, Transition::TRANSITION_ACTIVATE}));
  }

  /** @brief Stops to listen. */
  static void TearDownTestSuite() { running_.reset(); }

  /**
   * @brief Collects the messages of a topic for 2 s, and checks their times.
   * @param topic The name of the topic. Its parameter is `publish_` and this name.
   * @return The messages; empty when the topic is not published.
   */
  template <typename Message>
  static std::vector<Message> collect(const std::string & topic)
  {
    if (!running_->parameter<bool>("publish_" + topic)) {
      return {};
    }
    const auto messages = running_->collect<Message>(topic, 2s);
    const rclcpp::Time now = running_->node->now();
    EXPECT_GT(static_cast<double>(messages.size()), 2 * kSlowest) << topic;
    for (std::size_t i = 1; i < messages.size(); ++i) {
      EXPECT_GT(rclcpp::Time(messages[i].header.stamp), rclcpp::Time(messages[i - 1].header.stamp));
    }
    if (!messages.empty()) {
      const rclcpp::Time last(messages.back().header.stamp, now.get_clock_type());
      EXPECT_LT((now - last).seconds(), 0.5) << topic;
      EXPECT_GE((now - last).seconds(), 0.0) << topic;
    }
    return messages;
  }

  static inline std::unique_ptr<RunningNode> running_; /**< the node */
};

TEST_F(FeatureTest, PublishesTheSegments)
{
  const auto messages = collect<SegmentStateArray>("segments");
  if (messages.empty()) {
    GTEST_SKIP() << "publish_segments is false.";
  }
  const SegmentStateArray & last = messages.back();
  EXPECT_EQ(last.header.frame_id, running_->parameter<std::string>("frame"));
  ASSERT_EQ(last.segments.size(), 23U);
  EXPECT_EQ(last.segments.front().segment.name, "pelvis");
  for (const auto & state : last.segments) {
    const auto & q = state.pose.orientation;
    EXPECT_NEAR(std::hypot(std::hypot(q.w, q.x), std::hypot(q.y, q.z)), 1.0, 0.01)
      << state.segment.name;
    EXPECT_TRUE(std::isfinite(state.pose.position.z)) << state.segment.name;
    EXPECT_TRUE(std::isfinite(state.twist.linear.z)) << state.segment.name;
    EXPECT_TRUE(std::isfinite(state.twist.angular.z)) << state.segment.name;
  }
}

TEST_F(FeatureTest, PublishesTheJointAngles)
{
  const auto messages = collect<JointState>("joint_states");
  if (messages.empty()) {
    GTEST_SKIP() << "publish_joint_states is false.";
  }
  const JointState & last = messages.back();
  EXPECT_EQ(last.name.size(), 66U) << "22 joints with three angles";
  ASSERT_EQ(last.position.size(), last.name.size());
  for (std::size_t i = 0; i < last.name.size(); ++i) {
    EXPECT_LE(std::abs(last.position[i]), 3.15) << last.name[i] << " is not in rad";
  }
}

TEST_F(FeatureTest, PublishesTheCenterOfMass)
{
  const auto messages = collect<CenterOfMass>("center_of_mass");
  if (messages.empty()) {
    GTEST_SKIP() << "publish_center_of_mass is false.";
  }
  EXPECT_EQ(messages.back().header.frame_id, running_->parameter<std::string>("frame"));
  EXPECT_TRUE(std::isfinite(messages.back().position.z));
}

TEST_F(FeatureTest, NoParameterCanBeChangedWhileItIsConnected)
{
  const auto result = running_->node->set_parameter({"character", 1});
  EXPECT_FALSE(result.successful);
  EXPECT_FALSE(result.reason.empty());
}

TEST_F(FeatureTest, AnswersATriggerInTime)
{
  const rclcpp::Time called = running_->node->now();
  const auto answer = running_->call<Trigger>("send_trigger");
  ASSERT_TRUE(answer) << "no answer";
  EXPECT_LT((running_->node->now() - called).seconds(), 3.0);
  EXPECT_FALSE(answer->message.empty());
  std::cout << "  " << (answer->success ? "yes: " : "no: ") << answer->message << "\n";
}

TEST_F(FeatureTest, TellsItsStateOnDiagnostics)
{
  const std::string name = running_->node->get_fully_qualified_name();
  std::size_t own = 0;
  for (const DiagnosticArray & message : running_->collect<DiagnosticArray>("/diagnostics", 3s)) {
    for (const DiagnosticStatus & status : message.status) {
      if (status.name == name) {
        ++own;
        EXPECT_NE(status.level, DiagnosticStatus::ERROR) << status.message;
        EXPECT_FALSE(status.values.empty());
      }
    }
  }
  EXPECT_GE(own, 2U);
}

TEST_F(FeatureTest, SendsNothingWhileItIsInactive)
{
  if (!running_->parameter<bool>("publish_joint_states")) {
    GTEST_SKIP() << "publish_joint_states is false.";
  }
  ASSERT_TRUE(running_->change({Transition::TRANSITION_DEACTIVATE}));
  EXPECT_TRUE(running_->collect<JointState>("joint_states", 1s).empty());
  ASSERT_TRUE(running_->change({Transition::TRANSITION_ACTIVATE}));
  EXPECT_FALSE(running_->collect<JointState>("joint_states", 1s).empty());
}

TEST_F(FeatureTest, ConnectsAgainAndPublishesTheSensors)
{
  ASSERT_TRUE(
    running_->change({Transition::TRANSITION_DEACTIVATE, Transition::TRANSITION_CLEANUP}));
  const bool before = running_->parameter<bool>("publish_inertial");
  ASSERT_TRUE(running_->node->set_parameter({"publish_inertial", true}).successful);
  const bool has_sensors = running_->change({Transition::TRANSITION_CONFIGURE});
  if (!has_sensors) { /* the log says that MVN does not stream them */
    ASSERT_TRUE(running_->node->set_parameter({"publish_inertial", before}).successful);
    ASSERT_TRUE(running_->change({Transition::TRANSITION_CONFIGURE}));
  }
  ASSERT_TRUE(running_->change({Transition::TRANSITION_ACTIVATE}));
  if (!has_sensors) {
    GTEST_SKIP() << "MVN does not stream the Motion Tracker Kinematics.";
  }
  const auto messages = collect<InertialSensorArray>("inertial");
  ASSERT_FALSE(messages.empty());
  EXPECT_FALSE(messages.back().sensors.empty());
  for (const auto & sensor : messages.back().sensors) {
    EXPECT_FALSE(sensor.segment.name.empty());
    EXPECT_FALSE(sensor.header.frame_id.empty());
    EXPECT_TRUE(std::isfinite(sensor.orientation.w)) << sensor.name;
  }
}

}  // namespace
}  // namespace xsens_mvn_client_ros2::test

/**
 * @brief Runs the tests.
 * @param argc Number of words of the command.
 * @param argv The words: options of GoogleTest and of ROS.
 * @return 0 when all is well.
 */
int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
