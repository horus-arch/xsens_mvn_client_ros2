/**
 * @file diagnostics.cpp
 * @brief Writes how well the stream comes, for /diagnostics.
 */

#include "xsens_mvn_client_ros2/diagnostics.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>

#include <diagnostic_msgs/msg/key_value.hpp>

namespace xsens_mvn_client_ros2
{

namespace mvn = xsens_mvn_client;
using diagnostic_msgs::msg::DiagnosticStatus;

namespace
{

/**
 * @brief Finds the level of the status.
 * @param health How well it works.
 * @return OK, WARN or ERROR.
 */
std::uint8_t levelOf(mvn::Health health)
{
  if (health == mvn::Health::GOOD) {
    return DiagnosticStatus::OK;
  }
  return health == mvn::Health::WARNING ? DiagnosticStatus::WARN : DiagnosticStatus::ERROR;
}

/**
 * @brief Writes a number.
 * @param value The number.
 * @param decimals How many decimals.
 * @return The number, or "not known" for NaN.
 */
std::string numberOf(double value, int decimals)
{
  if (std::isnan(value)) {
    return "not known";
  }
  std::ostringstream text;
  text << std::fixed << std::setprecision(decimals) << value;
  return text.str();
}

/**
 * @brief Finds the kinds of data of which too little arrives.
 * @param report The report.
 * @param params The parameters: low_data.
 * @return A sentence for a person, or nothing.
 */
std::string lowOnes(const mvn::Report & report, const xsens_mvn::Params & params)
{
  std::string names;
  for (const mvn::StreamReport & stream : report.streams) {
    if (stream.is_wanted && stream.is_here && stream.arrived < params.low_data) {
      names += (names.empty() ? "" : ", ") + std::string(stream.name);
    }
  }
  return names.empty() ? ""
                       : "Less than " + numberOf(100.0 * params.low_data, 0) +
                           " % of the data arrives: " + names + ".";
}

}  // namespace

std::string warningOf(const mvn::Report & report, const xsens_mvn::Params & params)
{
  const std::string low = lowOnes(report, params);
  return report.warning + (report.warning.empty() || low.empty() ? "" : " ") + low;
}

DiagnosticStatus statusOf(const mvn::Report & report, const xsens_mvn::Params & params)
{
  DiagnosticStatus status;
  status.level = levelOf(report.health);
  status.message = report.message;
  if (const std::string low = lowOnes(report, params); !low.empty()) {
    status.level = std::max(status.level, DiagnosticStatus::WARN);
    status.message += " " + low;
  }
  const auto add = [&status](const std::string & key, const std::string & value) {
    auto & pair = status.values.emplace_back();
    pair.key = key;
    pair.value = value;
  };
  add("rate [Hz]", numberOf(report.rate, 1));
  add("datagrams that cannot be read", std::to_string(report.unreadable));
  add("errors while publishing", std::to_string(report.callback_errors));
  if (!report.callback_error.empty()) {
    add("last error while publishing", report.callback_error);
  }

  for (const mvn::StreamReport & stream : report.streams) {
    if (!stream.is_wanted) {
      continue;
    }
    const std::string name = std::string(stream.name) + ": ";
    add(name + "state", stream.is_here ? "comes" : "does not come");
    add(name + "rate [Hz]", numberOf(stream.rate, 1));
    add(name + "last one [s ago]", numberOf(stream.age, 2));
    add(name + "received", std::to_string(stream.received));
    add(name + "arrives [%]", numberOf(100.0 * stream.arrived, 0));
  }
  return status;
}

}  // namespace xsens_mvn_client_ros2
