/**
 * @file settings.hpp
 * @brief From the parameters of the node to the settings of the library.
 */

#pragma once

#include "xsens_mvn_client_ros2/xsens_mvn_parameters.hpp"
#include <xsens_mvn_client/types.hpp>

namespace xsens_mvn_client_ros2
{

/**
 * @brief Writes the parameters into the settings of the library, which have the same names. It
 * checks nothing: the library does that when it connects.
 * @param params The parameters.
 * @return The settings.
 */
[[nodiscard]] xsens_mvn_client::Settings settingsOf(const xsens_mvn::Params & params);

}  // namespace xsens_mvn_client_ros2
