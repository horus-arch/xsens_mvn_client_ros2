/**
 * @file data_publisher.cpp
 * @brief Publishes what MVN sends.
 */

#include "xsens_mvn_client_ros2/data_publisher.hpp"

#include <cmath>
#include <cstddef>
#include <type_traits>
#include <utility>

namespace xsens_mvn_client_ros2
{

namespace mvn = xsens_mvn_client;

namespace
{

constexpr std::size_t kDepth = 10; /**< messages that a topic keeps for a slow listener */

/**
 * @brief Copies three values.
 * @param from The values.
 * @param to Gets them: a Vector3 or a Point.
 */
template <typename Message>
void copy(const mvn::Vector3 & from, Message & to)
{
  to.x = from[0];
  to.y = from[1];
  to.z = from[2];
}

/**
 * @brief Copies an orientation.
 * @param from The orientation.
 * @param to Gets it.
 */
void copy(const mvn::Quaternion & from, geometry_msgs::msg::Quaternion & to)
{
  to.w = from[0];
  to.x = from[1];
  to.y = from[2];
  to.z = from[3];
}

}  // namespace

DataPublisher::DataPublisher(
  rclcpp_lifecycle::LifecycleNode & node, const xsens_mvn::Params & params)
: clock_(node.get_clock()), frame_(params.frame), sensor_frame_(std::string(node.get_name()) + "_")
{
  const auto topic = [&node](bool is_wanted, const std::string & name, auto & publisher) {
    using Message = typename std::decay_t<decltype(*publisher)>::ROSMessageType;
    if (is_wanted) {
      publisher = rclcpp::create_publisher<Message>(node, "~/" + name, rclcpp::QoS(kDepth));
    }
  };
  topic(params.publish_segments, "segments", segments_);
  topic(params.publish_joint_states, "joint_states", joint_states_);
  topic(params.publish_center_of_mass, "center_of_mass", center_of_mass_);
  topic(params.publish_inertial, "inertial", inertial_);
}

void DataPublisher::publish(const mvn::Segments & segments)
{
  SegmentStateArray msg;
  msg.header = headerOf(segments, frame_);
  msg.segments.reserve(segments.body.size());
  for (const mvn::Segment & segment : segments.body) {
    auto & state = msg.segments.emplace_back();
    state.header = msg.header;
    state.segment.name = segment.name;
    copy(segment.position, state.pose.position);
    copy(segment.orientation, state.pose.orientation);
    copy(segment.velocity, state.twist.linear);
    copy(segment.angular_velocity, state.twist.angular);
    copy(segment.acceleration, state.accel.linear);
    copy(segment.angular_acceleration, state.accel.angular);
  }
  segments_->publish(msg);
}

void DataPublisher::publish(const mvn::JointAngles & angles)
{
  JointState msg;
  msg.header = headerOf(angles, "");
  const auto add = [&msg](std::string_view joint, const char * plane, double angle) {
    if (std::isfinite(angle)) {
      msg.name.push_back(std::string(joint) + "_" + plane);
      msg.position.push_back(angle);
    }
  };
  for (const mvn::Joint & joint : angles.joints) {
    add(joint.name, "sagittal", joint.sagittal);
    add(joint.name, "frontal", joint.frontal);
    add(joint.name, "transverse", joint.transverse);
  }
  joint_states_->publish(msg);
}

void DataPublisher::publish(const mvn::CenterOfMass & center)
{
  CenterOfMass msg;
  msg.header = headerOf(center, frame_);
  copy(center.position, msg.position);
  copy(center.velocity, msg.velocity);
  copy(center.acceleration, msg.acceleration);
  center_of_mass_->publish(msg);
}

void DataPublisher::publish(const mvn::Sensors & sensors)
{
  InertialSensorArray msg;
  msg.header = headerOf(sensors, "");
  msg.sensors.reserve(sensors.sensors.size());
  for (const mvn::Sensor & from : sensors.sensors) {
    auto & sensor = msg.sensors.emplace_back();
    sensor.header.stamp = msg.header.stamp;
    sensor.header.frame_id = sensor_frame_ + std::string(from.segment);
    sensor.name = from.segment;
    sensor.segment.name = from.segment;
    copy(from.orientation, sensor.orientation);
    copy(from.angular_velocity, sensor.angular_velocity);
    copy(from.acceleration, sensor.linear_acceleration);
    copy(from.magnetic_field, sensor.magnetic_field);
  }
  inertial_->publish(msg);
}

std_msgs::msg::Header DataPublisher::headerOf(const mvn::Moment & moment, const std::string & frame)
{
  /* The library has a clock that never jumps, ROS has another one: take how long ago it was. Only
   * once for each moment, so that all its messages have exactly the same time. */
  if (moment.time != last_time_) {
    last_time_ = moment.time;
    last_stamp_ = clock_->now() - rclcpp::Duration(mvn::Clock::now() - moment.time);
  }
  std_msgs::msg::Header header;
  header.stamp = last_stamp_;
  header.frame_id = frame;
  return header;
}

}  // namespace xsens_mvn_client_ros2
