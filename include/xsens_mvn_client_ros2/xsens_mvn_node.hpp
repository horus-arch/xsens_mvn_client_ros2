/**
 * @file xsens_mvn_node.hpp
 * @brief The node of Xsens MVN.
 */

#pragma once

#include <memory>
#include <string>
#include <vector>

#include "xsens_mvn_client_ros2/data_publisher.hpp"
#include "xsens_mvn_client_ros2/xsens_mvn_parameters.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <xsens_mvn_client/client.hpp>

namespace xsens_mvn_client_ros2
{

/**
 * @brief A lifecycle node around the library: configure connects, activate turns the data on,
 * deactivate turns it off, cleanup disconnects.
 *
 * Threads: ROS calls the steps, the service and the timer one after the other. The library calls
 * back on a thread of its own, which publishes the data.
 */
class XsensMvnNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  /**
   * @brief Makes the node, its parameters and its service. It does not listen yet.
   * @param options Options of the node.
   */
  explicit XsensMvnNode(const rclcpp::NodeOptions & options);

  /** @brief Disconnects. */
  ~XsensMvnNode() override;

  XsensMvnNode(const XsensMvnNode &) = delete;
  XsensMvnNode & operator=(const XsensMvnNode &) = delete;
  XsensMvnNode(XsensMvnNode &&) = delete;
  XsensMvnNode & operator=(XsensMvnNode &&) = delete;

  /**
   * @brief Reads the parameters, and waits until MVN sends all that is published.
   * @return FAILURE when something is missing: the log says what. It can be tried again.
   */
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Turns the data on.
   * @return ERROR when the connection is gone: then on_error() disconnects.
   */
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Turns the data off. MVN goes on sending.
   * @return ERROR when the connection is gone: then on_error() disconnects.
   */
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;

  /** @brief Stops to listen. */
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;

  /** @brief Stops to listen, whatever the state is. */
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

  /** @brief Stops to listen after an error: then the node can be configured again. */
  CallbackReturn on_error(const rclcpp_lifecycle::State & state) override;

private:
  using Trigger = std_srvs::srv::Trigger;

  /**
   * @brief Refuses a change of a parameter while the node is connected: it would do nothing.
   * @param changes The parameters that somebody wants to change.
   * @return Yes, or no and what to do first.
   */
  [[nodiscard]] rcl_interfaces::msg::SetParametersResult allowChange(
    const std::vector<rclcpp::Parameter> & changes);

  /** @brief Warns about names in the parameter file that the node does not have. */
  void findUnknownParameters();

  /** @brief Ends all that runs, and stops to listen. */
  void close();

  /**
   * @brief The service ~/send_trigger: puts a marker into the recording that MVN makes. It answers
   * when MVN has done it, after 2 s at most.
   * @param response Gets if it worked, and why not.
   */
  void sendTrigger(Trigger::Response & response);

  /**
   * @brief Publishes how well the stream comes, and leaves active when something critical is lost.
   */
  void report();

  /**
   * @brief Writes a new warning into the log, or that it is over.
   * @param report How well the stream comes.
   */
  void logChange(const xsens_mvn_client::Report & report);

  /* -- Parameters ------------------------------ */
  std::shared_ptr<xsens_mvn::ParamListener> listener_; /**< the parameters, as they are now */
  xsens_mvn::Params params_;                           /**< as the last configure has read them */
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    change_handle_; /**< asks allowChange() */

  /* -- ROS ------------------------------------- */
  std::unique_ptr<DataPublisher> publisher_; /**< the data, from configure to cleanup */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr report_timer_; /**< calls report() while active */
  rclcpp::Service<Trigger>::SharedPtr trigger_service_;
  rclcpp::PreShutdownCallbackHandle shutdown_handle_;

  /* -- MVN ------------------------------------- */
  std::string warning_;             /**< the last one that is in the log */
  xsens_mvn_client::Client client_; /**< the last member: its thread uses the others */
};

}  // namespace xsens_mvn_client_ros2
