/**
 * @file performance_test.cpp
 * @brief Measures how fast and how regularly the messages of the node come, with MVN.
 *
 *   ros2 run xsens_mvn_client_ros2 performance_test
 *     --seconds 300                              for longer than 30 s
 *     --save /tmp/results                        another folder than performance_results
 *     --ros-args --params-file my_mvn.yaml       with your parameters
 *
 * The way of the data has two layers here, and each one is measured:
 *
 *   MVN --[driver: network, xsens_mvn_client, node]--> publish --[ROS 2]--> callback of the listener
 *
 * The performance test of xsens_mvn_client splits the first one further. The clock of the computer
 * with MVN is another one, so the first layer is how much longer a moment took than the fastest one.
 * The limits are at the top of this file.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "results.hpp"
#include "running_node.hpp"
#include <human_msgs/msg/center_of_mass.hpp>
#include <human_msgs/msg/inertial_sensor_array.hpp>
#include <human_msgs/msg/segment_state_array.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace xsens_mvn_client_ros2::test
{
namespace
{

using std_srvs::srv::Trigger;
using Transition = RunningNode::Transition;

/* The limits. First guesses, made without MVN: set them after the first runs with it. */
constexpr double kRateError = 0.06;       /**< part that the rate may be wrong */
constexpr double kLatency = 25.0;         /**< p95 from MVN to the listener [ms] */
constexpr double kRos = 5.0;              /**< p99 from publish to the listener [ms] */
constexpr double kTriggerAnswer = 3000.0; /**< longest time of ~/send_trigger [ms] */

int the_duration = 30;                          /**< how long it measures [s] */
std::string the_folder = "performance_results"; /**< where the results go */

/** @brief One message, and when it came to the listener. */
struct Arrival
{
  std::int64_t stamp{0}; /**< the time in the message, the same for all of one moment [ns] */
  double measured{0.0};  /**< the same [ms] */
  double published{0.0}; /**< when the node sent it, from the middleware [ms] */
  double arrived{0.0};   /**< when the listener got it [ms] */
};

/**
 * @brief Writes a time as a number.
 * @param time The time.
 * @return The time [ms].
 */
double toMilliseconds(const rclcpp::Time & time)
{
  return static_cast<double>(time.nanoseconds()) / 1e6;
}

/** @brief One long recording, that all tests look at. */
class PerformanceTest : public testing::Test
{
protected:
  /** @brief Connects and records. */
  static void SetUpTestSuite()
  {
    running_ = std::make_unique<RunningNode>();
    ASSERT_TRUE(
      running_->change({Transition::TRANSITION_CONFIGURE, Transition::TRANSITION_ACTIVATE}));
    results_ = std::make_unique<Results>(the_folder, "xsens_mvn_client_ros2");
    listen<human_msgs::msg::SegmentStateArray>("segments");
    listen<sensor_msgs::msg::JointState>("joint_states");
    listen<human_msgs::msg::CenterOfMass>("center_of_mass");
    listen<human_msgs::msg::InertialSensorArray>("inertial");
    ASSERT_FALSE(topics_.empty()) << "the parameters publish nothing";

    is_on_ = true;
    const std::clock_t start = std::clock();
    running_->listen(std::chrono::seconds(the_duration));
    const double load = static_cast<double>(std::clock() - start) / CLOCKS_PER_SEC / the_duration;
    is_on_ = false;
    results_->print(
      "XSENS MVN ROS 2 PERFORMANCE TEST\n  Topics: %zu\n  Duration: %d s\n  Middleware: %s\n"
      "  Load: %.1f %% of one processor core, node and listener",
      topics_.size(), the_duration, rmw_get_implementation_identifier(), 100.0 * load);
    for (const auto & [topic, messages] : topics_) {
      ASSERT_GT(messages.size(), 1U) << topic;
    }
  }

  /** @brief Stops to listen, and saves the results. */
  static void TearDownTestSuite()
  {
    subscriptions_.clear();
    running_.reset();
    results_.reset();
  }

  /**
   * @brief Listens to a topic, when the parameters publish it.
   * @tparam Message Its type.
   * @param topic Its name.
   */
  template <typename Message>
  static void listen(const std::string & topic)
  {
    if (!running_->parameter<bool>("publish_" + topic)) {
      return;
    }
    std::vector<Arrival> & messages = topics_[topic];
    messages.reserve(static_cast<std::size_t>(240 * (the_duration + 1)));
    subscriptions_.push_back(running_->subscribe<Message>(
      topic, [&messages](const Message & message, const rclcpp::MessageInfo & info) {
        const double now = toMilliseconds(running_->node->now());
        if (is_on_) {
          const rclcpp::Time stamp = message.header.stamp;
          messages.push_back(
            {stamp.nanoseconds(), toMilliseconds(stamp),
             static_cast<double>(info.get_rmw_message_info().source_timestamp) / 1e6, now});
        }
      }));
  }

  /**
   * @brief Finds the times between the messages of each topic.
   * @param moment Which moment of a message.
   * @return The times of all topics [ms].
   */
  static std::vector<double> intervals(double Arrival::*moment)
  {
    std::vector<double> all;
    for (const auto & [topic, messages] : topics_) {
      for (std::size_t i = 1; i < messages.size(); ++i) {
        all.push_back(messages[i].*moment - messages[i - 1].*moment);
      }
    }
    return all;
  }

  /**
   * @brief Finds the times from one moment of each message to another one.
   * @param from The first moment.
   * @param to The second.
   * @return The times of all topics [ms].
   */
  static std::vector<double> layer(double Arrival::*from, double Arrival::*to)
  {
    std::vector<double> all;
    for (const auto & [topic, messages] : topics_) {
      for (const Arrival & message : messages) {
        all.push_back(message.*to - message.*from);
      }
    }
    return all;
  }

  /** @brief Gives the usual time between two messages [ms]: MVN decides it. */
  static double period()
  {
    std::vector<double> all = intervals(&Arrival::measured);
    const auto middle = all.begin() + static_cast<std::ptrdiff_t>(all.size() / 2);
    std::nth_element(all.begin(), middle, all.end());
    return *middle;
  }

  static inline std::unique_ptr<Results> results_;     /**< screen and files */
  static inline std::unique_ptr<RunningNode> running_; /**< the node */
  static inline std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_; /**< listen */
  static inline std::map<std::string, std::vector<Arrival>> topics_; /**< the messages */
  static inline bool is_on_{false};                                  /**< it records */
};

TEST_F(PerformanceTest, RateOfTheMessages)
{
  results_->begin("RATE OF THE MESSAGES", "from the arrivals at the listener");
  for (const auto & [topic, messages] : topics_) {
    const double length = messages.back().arrived - messages.front().arrived;
    const double rate = 1000.0 * static_cast<double>(messages.size() - 1) / length;
    results_->print("  %s: %.2f messages per second", topic.c_str(), rate);
    EXPECT_NEAR(rate * period() / 1000.0, 1.0, kRateError) << topic << ": some are missing";
  }
}

TEST_F(PerformanceTest, JitterOfTheTime)
{
  results_->begin("JITTER OF THE TIME", "between the times in two messages of a topic");
  results_->add("interval", intervals(&Arrival::measured), {0.5 * period(), 1.5 * period()});
}

TEST_F(PerformanceTest, JitterOfTheMessages)
{
  results_->begin("JITTER OF THE MESSAGES", "time between two messages of a topic at the listener");
  const Statistics all = results_->add(
    "arrival_interval", intervals(&Arrival::arrived), {0.5 * period(), 1.5 * period()});
  EXPECT_NEAR(all.mean, period(), period() / 4);
}

TEST_F(PerformanceTest, LayerOfTheDriver)
{
  results_->begin(
    "LAYER 1, DRIVER", "MVN to publish: network, client and node; the fastest moment counts as 0");
  results_->add("driver", layer(&Arrival::measured, &Arrival::published));
}

TEST_F(PerformanceTest, LayerOfRos)
{
  results_->begin("LAYER 2, ROS 2", "publish to callback of the listener");
  for (const auto & [topic, messages] : topics_) {
    std::vector<double> times;
    for (const Arrival & message : messages) {
      times.push_back(message.arrived - message.published);
    }
    EXPECT_LT(results_->add("ros2: " + topic, times).p99, kRos) << topic;
  }
}

TEST_F(PerformanceTest, AllLayers)
{
  results_->begin("ALL LAYERS", "MVN to callback of the listener; the fastest moment counts as 0");
  EXPECT_LT(results_->add("total", layer(&Arrival::measured, &Arrival::arrived)).p95, kLatency);
}

TEST_F(PerformanceTest, SpreadOfTheTopics)
{
  if (topics_.size() < 2) {
    GTEST_SKIP() << "It needs two topics.";
  }
  results_->begin("SPREAD OF THE TOPICS", "first to last message of one moment at the listener");
  std::map<std::int64_t, std::pair<double, double>> moments;
  for (const auto & [topic, messages] : topics_) {
    for (const Arrival & message : messages) {
      const auto moment =
        moments.try_emplace(message.stamp, message.arrived, message.arrived).first;
      moment->second.first = std::min(moment->second.first, message.arrived);
      moment->second.second = std::max(moment->second.second, message.arrived);
    }
  }
  std::vector<double> spread;
  for (const auto & [stamp, moment] : moments) {
    spread.push_back(moment.second - moment.first);
  }
  EXPECT_LT(results_->add("spread", spread).p95, period());
}

TEST_F(PerformanceTest, TimeOfATrigger)
{
  std::vector<double> answered;
  for (int i = 0; i < 5; ++i) {
    const double start = toMilliseconds(running_->node->now());
    const auto answer = running_->call<Trigger>("send_trigger");
    answered.push_back(toMilliseconds(running_->node->now()) - start);
    ASSERT_TRUE(answer) << "no answer";
    if (!answer->success) {
      GTEST_SKIP() << answer->message;
    }
    running_->listen(std::chrono::seconds(1));
  }
  results_->begin("TRIGGER", "from the call of ~/send_trigger to its answer");
  EXPECT_LT(results_->add("trigger", answered).max, kTriggerAnswer);
}

}  // namespace
}  // namespace xsens_mvn_client_ros2::test

/**
 * @brief Measures and prints the results.
 * @param argc Number of words of the command.
 * @param argv The words, see the top of this file.
 * @return 0 when all is within the limits.
 */
int main(int argc, char ** argv)
{
  using namespace xsens_mvn_client_ros2;
  testing::InitGoogleTest(&argc, argv);
  const std::vector<std::string> words = rclcpp::init_and_remove_ros_arguments(argc, argv);
  for (std::size_t i = 1; i < words.size(); i += 2) {
    const bool has_value = i + 1 < words.size();
    if (has_value && words[i] == "--seconds") {
      test::the_duration = std::max(1, std::atoi(words[i + 1].c_str()));
    } else if (has_value && words[i] == "--save") {
      test::the_folder = words[i + 1];
    } else {
      std::fprintf(stderr, "%s: only --seconds and --save, with a value.\n", words[i].c_str());
      return 1;
    }
  }
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
