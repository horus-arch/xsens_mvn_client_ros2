/**
 * @file diagnostics_test.cpp
 * @brief What a person reads on /diagnostics.
 */

#include "xsens_mvn_client_ros2/diagnostics.hpp"

#include <gtest/gtest.h>

#include <map>
#include <string>

namespace xsens_mvn_client_ros2
{
namespace
{

namespace mvn = xsens_mvn_client;
using diagnostic_msgs::msg::DiagnosticStatus;

TEST(DiagnosticsTest, SaysHowEachKindThatIsWantedComes)
{
  mvn::Report report;
  report.health = mvn::Health::WARNING;
  report.message = "60 Hz.";
  report.rate = 59.96;
  mvn::StreamReport & angles = report.streams.emplace_back();
  angles.name = "joint_angles";
  angles.is_wanted = true;
  angles.is_here = true;
  angles.arrived = 0.79;
  report.streams.emplace_back().name = "points";

  const DiagnosticStatus status = statusOf(report, xsens_mvn::Params());
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "60 Hz. Less than 80 % of the data arrives: joint_angles.");
  std::map<std::string, std::string> values;
  for (const auto & pair : status.values) {
    values[pair.key] = pair.value;
  }
  EXPECT_EQ(values.size(), status.values.size()) << "each name is there once";
  EXPECT_EQ(values["rate [Hz]"], "60.0");
  EXPECT_EQ(values["joint_angles: state"], "comes");
  EXPECT_EQ(values["joint_angles: arrives [%]"], "79");
  EXPECT_EQ(values["joint_angles: last one [s ago]"], "not known");
  EXPECT_EQ(values.count("points: state"), 0U) << "nobody wants them";
}

TEST(DiagnosticsTest, TheLevelIsThatOfTheLibrary)
{
  mvn::Report report;
  EXPECT_EQ(statusOf(report, xsens_mvn::Params()).level, DiagnosticStatus::ERROR);
  report.health = mvn::Health::WARNING;
  EXPECT_EQ(statusOf(report, xsens_mvn::Params()).level, DiagnosticStatus::WARN);
  report.health = mvn::Health::GOOD;
  EXPECT_EQ(statusOf(report, xsens_mvn::Params()).level, DiagnosticStatus::OK);
}

TEST(DiagnosticsTest, AWarningHasBothParts)
{
  mvn::Report report;
  xsens_mvn::Params params;
  EXPECT_EQ(warningOf(report, params), "");
  report.warning = "MVN does not send: Points.";
  EXPECT_EQ(warningOf(report, params), report.warning);
  mvn::StreamReport & segments = report.streams.emplace_back();
  segments.name = "segments";
  segments.is_wanted = true;
  segments.is_here = true;
  EXPECT_EQ(warningOf(report, params), report.warning) << "it is not known yet";
  segments.arrived = 0.5;
  EXPECT_EQ(
    warningOf(report, params), report.warning + " Less than 80 % of the data arrives: segments.");
}

}  // namespace
}  // namespace xsens_mvn_client_ros2

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
