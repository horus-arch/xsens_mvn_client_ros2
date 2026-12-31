/**
 * @file data_publisher_test.cpp
 * @brief What arrives on the topics.
 */

#include "xsens_mvn_client_ros2/data_publisher.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace xsens_mvn_client_ros2
{
namespace
{

namespace mvn = xsens_mvn_client;
using human_msgs::msg::CenterOfMass;
using human_msgs::msg::InertialSensorArray;
using human_msgs::msg::SegmentStateArray;
using sensor_msgs::msg::JointState;

/** @brief A node with the topics, and somebody who listens to them. */
class DataPublisherTest : public testing::Test
{
protected:
  /**
   * @brief Makes the publisher.
   * @param changes Parameters with another value than their default.
   */
  void make(const std::vector<rclcpp::Parameter> & changes = {})
  {
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "xsens_mvn", rclcpp::NodeOptions().parameter_overrides(changes).use_global_arguments(false));
    publisher_ =
      std::make_unique<DataPublisher>(*node_, xsens_mvn::ParamListener(node_).get_params());
    executor_.add_node(node_->get_node_base_interface());
  }

  /**
   * @brief Listens to a topic, publishes, and waits for the message.
   * @tparam Message Its type.
   * @param topic Its name.
   * @param data What is published.
   * @return The message.
   */
  template <typename Message, typename Data>
  Message publish(const std::string & topic, const Data & data)
  {
    std::shared_ptr<Message> got;
    const auto subscription = node_->create_subscription<Message>(
      topic, 10, [&got](const Message & message) { got = std::make_shared<Message>(message); });
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (subscription->get_publisher_count() == 0 && std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(10));
    }
    publisher_->publish(data);
    while (!got && std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(got) << topic;
    return got ? *got : Message();
  }

  /**
   * @brief Makes data that was measured 200 ms ago.
   * @tparam Data Its type.
   * @return The data, without values.
   */
  template <typename Data>
  Data measured()
  {
    Data data;
    data.time = time_;
    return data;
  }

  /**
   * @brief Says how old a message is.
   * @param header Its header.
   * @return Its age [s].
   */
  double ageOf(const std_msgs::msg::Header & header)
  {
    return (node_->now() - rclcpp::Time(header.stamp)).seconds();
  }

  mvn::Clock::time_point time_{
    mvn::Clock::now() - std::chrono::milliseconds(200)};  /**< when all was measured */
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_; /**< the node */
  std::unique_ptr<DataPublisher> publisher_;              /**< what is tested */
  rclcpp::executors::SingleThreadedExecutor executor_;    /**< runs it */
};

TEST_F(DataPublisherTest, TheSegmentsHaveTheirNamesAndValues)
{
  make({{"frame", "suit"}});
  auto segments = measured<mvn::Segments>();
  mvn::Segment & foot = segments.body.emplace_back();
  foot.name = "right_foot";
  foot.position = {1, 2, 3};
  foot.orientation = {0.1, 0.2, 0.3, 0.4};
  foot.velocity = {4, 5, 6};
  foot.angular_velocity = {7, 8, 9};
  segments.props.emplace_back().name = "prop_1";
  const auto msg = publish<SegmentStateArray>("/xsens_mvn/segments", segments);
  EXPECT_NEAR(ageOf(msg.header), 0.2, 0.15);
  EXPECT_EQ(msg.header.frame_id, "suit");
  ASSERT_EQ(msg.segments.size(), 1U) << "a prop is no segment of the body";
  const auto & state = msg.segments.front();
  EXPECT_EQ(state.header, msg.header);
  EXPECT_EQ(state.segment.name, "right_foot");
  EXPECT_EQ(state.pose.position.z, 3.0);
  EXPECT_EQ(state.pose.orientation.w, 0.1);
  EXPECT_EQ(state.pose.orientation.z, 0.4);
  EXPECT_EQ(state.twist.linear.x, 4.0);
  EXPECT_EQ(state.twist.angular.y, 8.0);
  EXPECT_TRUE(std::isnan(state.accel.linear.x)) << "it was not sent";
}

TEST_F(DataPublisherTest, AJointHasThreeAnglesAndTheMissingOnesAreLeftOut)
{
  make();
  auto angles = measured<mvn::JointAngles>();
  angles.joints = {{"right_knee", 0.5, -0.1, 0.2}, {"l5_s1", mvn::kNaN, 0.3, mvn::kNaN}};
  angles.ergonomic = {{"pelvis_t8", 1.0, 1.0, 1.0}};
  const auto msg = publish<JointState>("/xsens_mvn/joint_states", angles);
  EXPECT_EQ(
    msg.name,
    (std::vector<std::string>{
      "right_knee_sagittal", "right_knee_frontal", "right_knee_transverse", "l5_s1_frontal"}));
  EXPECT_EQ(msg.position, (std::vector<double>{0.5, -0.1, 0.2, 0.3}));
  EXPECT_NEAR(ageOf(msg.header), 0.2, 0.15);
}

TEST_F(DataPublisherTest, AllMessagesOfAMomentHaveTheSameTime)
{
  make();
  auto center = measured<mvn::CenterOfMass>();
  center.position = {0.1, 0.2, 0.9};
  const auto first = publish<CenterOfMass>("/xsens_mvn/center_of_mass", center);
  EXPECT_EQ(first.position.z, 0.9);
  EXPECT_TRUE(std::isnan(first.velocity.x));
  EXPECT_EQ(first.header.frame_id, "mvn_world");
  const auto second = publish<JointState>("/xsens_mvn/joint_states", measured<mvn::JointAngles>());
  EXPECT_EQ(first.header.stamp, second.header.stamp);
}

TEST_F(DataPublisherTest, ASensorHasItsSegmentAndItsOwnFrame)
{
  make({{"publish_inertial", true}});
  auto sensors = measured<mvn::Sensors>();
  mvn::Sensor & pelvis = sensors.sensors.emplace_back();
  pelvis.segment = "pelvis";
  pelvis.acceleration = {0, 0, 9.8};
  pelvis.angular_velocity = {1, 2, 3};
  pelvis.orientation = {1, 0, 0, 0};
  const auto msg = publish<InertialSensorArray>("/xsens_mvn/inertial", sensors);
  ASSERT_EQ(msg.sensors.size(), 1U);
  const auto & sensor = msg.sensors.front();
  EXPECT_EQ(sensor.name, "pelvis");
  EXPECT_EQ(sensor.segment.name, "pelvis");
  EXPECT_EQ(sensor.header.frame_id, "xsens_mvn_pelvis");
  EXPECT_EQ(sensor.header.stamp, msg.header.stamp);
  EXPECT_EQ(sensor.linear_acceleration.z, 9.8);
  EXPECT_EQ(sensor.angular_velocity.y, 2.0);
  EXPECT_EQ(sensor.orientation.w, 1.0);
  EXPECT_TRUE(std::isnan(sensor.magnetic_field.x));
}

TEST_F(DataPublisherTest, OnlyWhatIsWantedHasATopic)
{
  make({{"publish_segments", false}});
  EXPECT_EQ(node_->count_publishers("/xsens_mvn/segments"), 0U);
  EXPECT_EQ(node_->count_publishers("/xsens_mvn/inertial"), 0U);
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
