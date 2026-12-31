/**
 * @file xsens_mvn_node.cpp
 * @brief The node of Xsens MVN.
 */

#include "xsens_mvn_client_ros2/xsens_mvn_node.hpp"

#include <chrono>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "xsens_mvn_client_ros2/diagnostics.hpp"
#include "xsens_mvn_client_ros2/settings.hpp"
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace xsens_mvn_client_ros2
{

namespace mvn = xsens_mvn_client;
using lifecycle_msgs::msg::State;

XsensMvnNode::XsensMvnNode(const rclcpp::NodeOptions & options)
: LifecycleNode("xsens_mvn", options),
  listener_(
    std::make_shared<xsens_mvn::ParamListener>(get_node_parameters_interface(), get_logger())),
  diagnostics_(rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    *this, "/diagnostics", rclcpp::QoS(10)))
{
  change_handle_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & changes) { return allowChange(changes); });

  trigger_service_ = create_service<Trigger>(
    "~/send_trigger",
    [this](
      const std::shared_ptr<Trigger::Request> & /*request*/,
      const std::shared_ptr<Trigger::Response> & response) { sendTrigger(*response); });

  client_.onError(
    [this](const mvn::Error & error) { RCLCPP_ERROR(get_logger(), "%s", error.message.c_str()); });
  client_.onWarning(
    [this](const std::string & warning) { RCLCPP_WARN(get_logger(), "%s", warning.c_str()); });

  /* Ctrl-C ends the step configure, which can wait long for MVN. */
  shutdown_handle_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
    [this]() { client_.disconnect(); });
}

XsensMvnNode::~XsensMvnNode()
{
  get_node_base_interface()->get_context()->remove_pre_shutdown_callback(shutdown_handle_);
  close();
}

/* -- The steps of the lifecycle ---------------------------------------------------------------- */

XsensMvnNode::CallbackReturn XsensMvnNode::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  params_ = listener_->get_params();
  findUnknownParameters();

  /* The library waits for what has a callback, and only for that. */
  const auto publish = [this](const auto & data) { publisher_->publish(data); };
  client_.onSegments(nullptr);
  client_.onJointAngles(nullptr);
  client_.onCenterOfMass(nullptr);
  client_.onSensors(nullptr);
  if (params_.publish_segments) {
    client_.onSegments(publish);
  }
  if (params_.publish_joint_states) {
    client_.onJointAngles(publish);
  }
  if (params_.publish_center_of_mass) {
    client_.onCenterOfMass(publish);
  }
  if (params_.publish_inertial) {
    client_.onSensors(publish);
  }
  publisher_ = std::make_unique<DataPublisher>(*this, params_);
  if (const mvn::Error error = client_.connect(settingsOf(params_)); error) {
    RCLCPP_ERROR(get_logger(), "%s", error.message.c_str());
    publisher_.reset();
    return CallbackReturn::FAILURE;
  }
  RCLCPP_INFO(
    get_logger(), "MVN streams from %s, port %d.", client_.info().sender.c_str(),
    static_cast<int>(params_.port));
  return CallbackReturn::SUCCESS;
}

XsensMvnNode::CallbackReturn XsensMvnNode::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  if (client_.startStreaming()) {
    return CallbackReturn::ERROR; /* the connection is gone, and the log says so already */
  }
  report_timer_ = create_wall_timer(
    std::chrono::duration<double>(params_.diagnostics_period), [this]() { report(); });
  return CallbackReturn::SUCCESS;
}

XsensMvnNode::CallbackReturn XsensMvnNode::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  report_timer_.reset();
  if (client_.stopStreaming()) {
    return CallbackReturn::ERROR; /* the connection is gone, and the log says so already */
  }
  return CallbackReturn::SUCCESS;
}

XsensMvnNode::CallbackReturn XsensMvnNode::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  close();
  return CallbackReturn::SUCCESS;
}

XsensMvnNode::CallbackReturn XsensMvnNode::on_shutdown(const rclcpp_lifecycle::State & /*state*/)
{
  close();
  return CallbackReturn::SUCCESS;
}

XsensMvnNode::CallbackReturn XsensMvnNode::on_error(const rclcpp_lifecycle::State & /*state*/)
{
  close();
  return CallbackReturn::SUCCESS;
}

void XsensMvnNode::close()
{
  report_timer_.reset();
  client_.disconnect(); /* first: its thread uses the publisher */
  publisher_.reset();
  warning_.clear();
}

/* -- Parameters -------------------------------------------------------------------------------- */

rcl_interfaces::msg::SetParametersResult XsensMvnNode::allowChange(
  const std::vector<rclcpp::Parameter> & changes)
{
  rcl_interfaces::msg::SetParametersResult result;
  const auto state = get_current_state().id();
  result.successful =
    state != State::PRIMARY_STATE_INACTIVE && state != State::PRIMARY_STATE_ACTIVE;
  if (!result.successful && !changes.empty()) {
    result.reason = "Only the step configure reads '" + changes.front().get_name() +
                    "': do the step cleanup first, change it, then configure again.";
  }
  return result;
}

void XsensMvnNode::findUnknownParameters()
{
  for (const auto & [name, value] : get_node_parameters_interface()->get_parameter_overrides()) {
    if (!has_parameter(name)) {
      RCLCPP_WARN(
        get_logger(), "The parameter '%s' does nothing: its name is wrong.", name.c_str());
    }
  }
}

/* -- The service ------------------------------------------------------------------------------- */

void XsensMvnNode::sendTrigger(Trigger::Response & response)
{
  /* The time of ROS in the text: with it the two recordings can be laid on each other. */
  std::ostringstream text;
  text << "trigger " << std::fixed << std::setprecision(3) << now().seconds();
  const mvn::Error error = client_.addMarker(text.str());
  response.success = !error;
  response.message = error ? error.message : "MVN has the marker \"" + text.str() + "\".";
}

/* -- /diagnostics ------------------------------------------------------------------------------ */

void XsensMvnNode::report()
{
  const mvn::Report report = client_.report();
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = now();
  msg.status.push_back(statusOf(report, params_));
  msg.status.front().name = get_fully_qualified_name();
  msg.status.front().hardware_id = "MVN at " + client_.info().sender;
  diagnostics_->publish(msg);

  logChange(report);
  if (report.health == mvn::Health::ERROR) {
    client_.disconnect();
    deactivate(); /* without a connection it ends with an error: then on_error(), unconfigured */
  }
}

void XsensMvnNode::logChange(const mvn::Report & report)
{
  if (report.health == mvn::Health::ERROR) {
    return; /* onError() has written it already */
  }
  const std::string warning = warningOf(report, params_);
  if (warning.empty() && !warning_.empty()) {
    RCLCPP_INFO(get_logger(), "The warning is over.");
  } else if (warning != warning_) {
    RCLCPP_WARN(get_logger(), "%s", warning.c_str());
  }
  warning_ = warning;
}

}  // namespace xsens_mvn_client_ros2

RCLCPP_COMPONENTS_REGISTER_NODE(xsens_mvn_client_ros2::XsensMvnNode)
