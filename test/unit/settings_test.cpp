/**
 * @file settings_test.cpp
 * @brief Each parameter reaches its setting of the library.
 */

#include "xsens_mvn_client_ros2/settings.hpp"

#include <gtest/gtest.h>

#include <chrono>

namespace xsens_mvn_client_ros2
{
namespace
{

namespace mvn = xsens_mvn_client;

TEST(SettingsTest, TheDefaultsAreThoseOfTheLibrary)
{
  const mvn::Settings settings = settingsOf(xsens_mvn::Params());
  const mvn::Settings library;
  EXPECT_FALSE(mvn::check(settings));
  EXPECT_EQ(settings.port, library.port);
  EXPECT_EQ(settings.character, library.character);
  EXPECT_EQ(settings.connect_timeout, library.connect_timeout);
  EXPECT_EQ(settings.lost_timeout, library.lost_timeout);
  EXPECT_EQ(settings.critical, library.critical);
  EXPECT_EQ(settings.time_source, library.time_source);
  EXPECT_EQ(settings.remote_port, library.remote_port);
  EXPECT_EQ(settings.remote_address, library.remote_address);
  EXPECT_EQ(settings.magnetic_unit, library.magnetic_unit);
}

TEST(SettingsTest, EachParameterIsUsed)
{
  xsens_mvn::Params params;
  params.port = 9764;
  params.character = 2;
  params.connect_timeout = 1.5;
  params.lost_timeout = 5.0;
  params.critical = {"segments"};
  params.time_source = "arrival";
  params.remote_port = 6005;
  params.remote_address = "192.168.1.255";
  params.magnetic_unit = 5e-5;
  const mvn::Settings settings = settingsOf(params);
  EXPECT_EQ(settings.port, 9764);
  EXPECT_EQ(settings.character, 2);
  EXPECT_EQ(settings.connect_timeout, std::chrono::milliseconds(1500));
  EXPECT_EQ(settings.lost_timeout, std::chrono::seconds(5));
  EXPECT_EQ(settings.critical, std::vector<std::string>{"segments"});
  EXPECT_EQ(settings.time_source, mvn::TimeSource::ARRIVAL);
  EXPECT_EQ(settings.remote_port, 6005);
  EXPECT_EQ(settings.remote_address, "192.168.1.255");
  EXPECT_EQ(settings.magnetic_unit, 5e-5);
}

}  // namespace
}  // namespace xsens_mvn_client_ros2

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
