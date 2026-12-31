/**
 * @file diagnostics.hpp
 * @brief Writes how well the stream comes, for /diagnostics.
 */

#pragma once

#include <string>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <xsens_mvn_client/types.hpp>
#include <xsens_mvn_client_ros2/xsens_mvn_parameters.hpp>

namespace xsens_mvn_client_ros2
{

/**
 * @brief Writes the report of the library as a status of ROS, with the warning of the node.
 * @param report The report.
 * @param params The parameters: low_data.
 * @return The status; its name and its hardware_id are for the node.
 */
[[nodiscard]] diagnostic_msgs::msg::DiagnosticStatus statusOf(
  const xsens_mvn_client::Report & report, const xsens_mvn::Params & params);

/**
 * @brief Writes what a person should look at.
 * @param report The report.
 * @param params The parameters: low_data.
 * @return The warnings of the library and of the node, or nothing.
 */
[[nodiscard]] std::string warningOf(
  const xsens_mvn_client::Report & report, const xsens_mvn::Params & params);

}  // namespace xsens_mvn_client_ros2
