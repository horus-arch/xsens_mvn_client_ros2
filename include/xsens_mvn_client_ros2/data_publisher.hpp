/**
 * @file data_publisher.hpp
 * @brief Publishes what MVN sends.
 */

#pragma once

#include <string>

#include "xsens_mvn_client_ros2/xsens_mvn_parameters.hpp"
#include <human_msgs/msg/center_of_mass.hpp>
#include <human_msgs/msg/inertial_sensor_array.hpp>
#include <human_msgs/msg/segment_state_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <xsens_mvn_client/types.hpp>

namespace xsens_mvn_client_ros2
{

/**
 * @brief The topics with the data, and the messages on them. It calculates nothing.
 *
 * These are plain publishers, not those of a lifecycle node: the library sends data only between
 * activate and deactivate. All messages of one moment have the same time.
 */
class DataPublisher
{
public:
  /**
   * @brief Makes the topics that the parameters ask for.
   * @param node The node that they belong to.
   * @param params Its parameters.
   */
  DataPublisher(rclcpp_lifecycle::LifecycleNode & node, const xsens_mvn::Params & params);

  /**
   * @brief Publishes the 23 segments of the body, without fingers and props. A value that is
   * missing is NaN.
   * @param segments The segments.
   */
  void publish(const xsens_mvn_client::Segments & segments);

  /**
   * @brief Publishes the joint angles, three for each joint, as `right_knee_sagittal`. An angle
   * that is missing is left out.
   * @param angles The angles.
   */
  void publish(const xsens_mvn_client::JointAngles & angles);

  /**
   * @brief Publishes the center of mass.
   * @param center The center of mass.
   */
  void publish(const xsens_mvn_client::CenterOfMass & center);

  /**
   * @brief Publishes what the sensors of the suit measure.
   * @param sensors The sensors.
   */
  void publish(const xsens_mvn_client::Sensors & sensors);

private:
  using CenterOfMass = human_msgs::msg::CenterOfMass;
  using InertialSensorArray = human_msgs::msg::InertialSensorArray;
  using JointState = sensor_msgs::msg::JointState;
  using SegmentStateArray = human_msgs::msg::SegmentStateArray;

  /**
   * @brief Writes the header of a message.
   * @param moment When it was measured.
   * @param frame The frame of its values, or nothing.
   * @return The header, with the time on the clock of ROS.
   */
  [[nodiscard]] std_msgs::msg::Header headerOf(
    const xsens_mvn_client::Moment & moment, const std::string & frame);

  rclcpp::Clock::SharedPtr clock_;
  std::string frame_;        /**< the fixed frame of MVN */
  std::string sensor_frame_; /**< begin of the frame of each sensor */

  xsens_mvn_client::Clock::time_point last_time_; /**< of the last moment that was published */
  rclcpp::Time last_stamp_;                       /**< the same on the clock of ROS */

  /* Those that are not wanted are empty. */
  rclcpp::Publisher<SegmentStateArray>::SharedPtr segments_;
  rclcpp::Publisher<JointState>::SharedPtr joint_states_;
  rclcpp::Publisher<CenterOfMass>::SharedPtr center_of_mass_;
  rclcpp::Publisher<InertialSensorArray>::SharedPtr inertial_;
};

}  // namespace xsens_mvn_client_ros2
