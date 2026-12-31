/**
 * @file settings.cpp
 * @brief From the parameters of the node to the settings of the library.
 */

#include "xsens_mvn_client_ros2/settings.hpp"

#include <chrono>

namespace xsens_mvn_client_ros2
{

namespace mvn = xsens_mvn_client;

namespace
{

/**
 * @brief Turns a time of the parameters into one of the library.
 * @param seconds The time [s].
 * @return The time, rounded.
 */
std::chrono::milliseconds timeOf(double seconds)
{
  return std::chrono::round<std::chrono::milliseconds>(std::chrono::duration<double>(seconds));
}

}  // namespace

mvn::Settings settingsOf(const xsens_mvn::Params & params)
{
  mvn::Settings settings; /* what is not a parameter keeps the default of the library */
  settings.port = static_cast<int>(params.port);
  settings.character = static_cast<int>(params.character);
  settings.connect_timeout = timeOf(params.connect_timeout);
  settings.lost_timeout = timeOf(params.lost_timeout);
  settings.critical = params.critical;
  settings.time_source =
    params.time_source == "arrival" ? mvn::TimeSource::ARRIVAL : mvn::TimeSource::ESTIMATE;
  settings.remote_port = static_cast<int>(params.remote_port);
  settings.remote_address = params.remote_address;
  settings.magnetic_unit = params.magnetic_unit;
  return settings;
}

}  // namespace xsens_mvn_client_ros2
