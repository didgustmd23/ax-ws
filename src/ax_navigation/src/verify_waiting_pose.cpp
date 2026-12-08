#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "ax_interfaces/msg/actuation_state.hpp"
#include "ax_interfaces/msg/localization_health.hpp"
#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/empty.hpp"

namespace ax_navigation
{
using namespace std::chrono_literals;
using Steady = std::chrono::steady_clock;
using Actuation = ax_interfaces::msg::ActuationState;
using Health = ax_interfaces::msg::LocalizationHealth;
using Estimate = geometry_msgs::msg::PoseWithCovarianceStamped;
using Empty = std_srvs::srv::Empty;
using Pose = geometry_msgs::msg::PoseStamped;

bool valid_orientation(const geometry_msgs::msg::Quaternion & q)
{
  return std::abs(q.x) <= 1e-5 && std::abs(q.y) <= 1e-5 &&
    std::abs(std::hypot(q.z, q.w) - 1.0) <= 1e-5;
}

double yaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

class WaitingApproachPose : public BT::SyncActionNode
{
public:
  using BT::SyncActionNode::SyncActionNode;

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<Pose>("goal"), BT::OutputPort<Pose>("approach")};
  }

  BT::NodeStatus tick() override
  {
    const auto goal = getInput<Pose>("goal");
    if (!goal || goal->header.frame_id != "map" || !valid_orientation(goal->pose.orientation)) {
      return BT::NodeStatus::FAILURE;
    }
    auto approach = goal.value();
    const auto heading = yaw(approach.pose.orientation);
    approach.pose.position.x -= 0.35 * std::cos(heading);
    approach.pose.position.y -= 0.35 * std::sin(heading);
    setOutput("approach", approach);
    return BT::NodeStatus::SUCCESS;
  }
};

class VerifyWaitingPose : public BT::StatefulActionNode
{
public:
  VerifyWaitingPose(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")),
    group_(node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false))
  {
    const std::string ns = node_->get_namespace();
    robot_ = ns.substr(ns.find_last_of('/') + 1);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    const auto state_qos = rclcpp::QoS(1).reliable().transient_local();
    actuation_ = node_->create_subscription<Actuation>(
      "safety/actuation_state", state_qos, [this](Actuation::ConstSharedPtr msg) {
        stop_ = msg;
        stop_received_ = Steady::now();
      }, options);
    health_ = node_->create_subscription<Health>(
      "localization/health", state_qos, [this](Health::ConstSharedPtr msg) {
        localization_ = msg;
        health_received_ = Steady::now();
      }, options);
    pose_ = node_->create_subscription<Estimate>(
      "amcl_pose", rclcpp::QoS(1).best_effort(), [this](Estimate::ConstSharedPtr msg) {
        estimate_ = msg;
        estimate_received_ = Steady::now();
      }, options);
    refresh_ = node_->create_client<Empty>("request_nomotion_update", rclcpp::ServicesQoS(), group_);
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<bool>("allow_correction", false, "Permit a single new path to this goal"),
      BT::InputPort<bool>("destination", false, "Apply the destination parking tolerance"),
      BT::OutputPort<bool>("needs_correction")};
  }

  BT::NodeStatus onStart() override
  {
    const auto goal = getInput<geometry_msgs::msg::PoseStamped>("goal");
    if (!goal || goal->header.frame_id != "map") {
      return BT::NodeStatus::FAILURE;
    }
    target_ = goal->pose;
    start_stamp_ = node_->now().nanoseconds();
    deadline_ = Steady::now() + 12s;
    next_update_ = Steady::now();
    update_count_ = 0;
    last_sample_stamp_ = 0;
    setOutput("needs_correction", false);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    executor_.spin_some(2ms);
    const auto now = Steady::now();
    const auto ros_now = node_->now().nanoseconds();
    const auto goal = getInput<geometry_msgs::msg::PoseStamped>("goal");
    if (!goal || goal->header.frame_id != "map" || goal->pose != target_) {
      onHalted();
      return failure("goal changed during stationary confirmation");
    }
    if (now >= deadline_ || ros_now < start_stamp_) {
      onHalted();
      RCLCPP_WARN(node_->get_logger(), "Wait pose: %u fresh stationary scans before timeout", update_count_);
      return failure("fresh stationary localization confirmation timed out");
    }
    if (!fresh_stop(now, ros_now)) {
      if (stop_ && stop_->state != Actuation::STOPPED) {
        onHalted();
        last_sample_stamp_ = 0;
        update_count_ = 0;
      }
      return BT::NodeStatus::RUNNING;
    }
    if (last_sample_stamp_ == 0) {
      last_sample_stamp_ = ros_now;
    }
    if (estimate_ && estimate_->header.frame_id == "map" &&
      stamp(estimate_->header.stamp) > last_sample_stamp_ &&
      fresh(estimate_->header.stamp, estimate_received_, ros_now, now, 500ms))
    {
      last_sample_stamp_ = stamp(estimate_->header.stamp);
      ++update_count_;
    }
    if (update_count_ < 6 || !fresh_localization(now, ros_now)) {
      if (request_id_ && now >= next_update_ + 500ms) {
        onHalted();
      }
      if (!request_id_ && now >= next_update_ && refresh_->service_is_ready()) {
        auto request = refresh_->async_send_request(std::make_shared<Empty::Request>(),
          [this](rclcpp::Client<Empty>::SharedFuture) {request_id_.reset();});
        request_id_ = request.request_id;
        next_update_ = now + 500ms;
      }
      return BT::NodeStatus::RUNNING;
    }
    onHalted();
    const auto & measured = estimate_->pose.pose;
    if (!valid_orientation(measured.orientation) || !valid_orientation(target_.orientation)) {
      return failure("invalid stationary orientation");
    }
    const double distance = std::hypot(measured.position.x - target_.position.x,
      measured.position.y - target_.position.y);
    const double heading = std::abs(std::remainder(yaw(measured.orientation) - yaw(target_.orientation),
      2.0 * std::acos(-1.0)));
    if (!std::isfinite(distance) || !std::isfinite(heading)) {
      return failure("invalid stationary pose");
    }
    const bool allow_correction = getInput<bool>("allow_correction").value();
    const bool destination = getInput<bool>("destination").value();
    // The correction needs room for the residual map localization error at the waiting pose.
    const double position_limit = allow_correction ? (destination ? 0.035 : 0.065) : (destination ? 0.055 : 0.080);
    const double heading_limit = allow_correction ? (destination ? 0.045 : 0.060) : (destination ? 0.055 : 0.080);
    const bool correction = distance > position_limit || heading > heading_limit;
    if (correction && !stop_->drive_allowed) {
      return failure("drive permission unavailable for parking correction");
    }
    if (correction && !allow_correction) {
      RCLCPP_WARN(node_->get_logger(), "Wait pose after correction: %.3f m, %.3f rad", distance,
        heading);
      return failure("parking pose outside tolerance after correction");
    }
    setOutput("needs_correction", correction);
    RCLCPP_INFO(node_->get_logger(), "Wait pose after stationary scans: %.3f m, %.3f rad%s",
      distance, heading, correction ? ", correcting" : "");
    return BT::NodeStatus::SUCCESS;
  }

  void onHalted() override
  {
    if (request_id_) {
      refresh_->remove_pending_request(*request_id_);
      request_id_.reset();
    }
  }

private:
  static int64_t stamp(const builtin_interfaces::msg::Time & time)
  {
    return static_cast<int64_t>(time.sec) * 1000000000LL + time.nanosec;
  }

  static bool fresh(const builtin_interfaces::msg::Time & sample, Steady::time_point received,
    int64_t ros_now, Steady::time_point now, std::chrono::nanoseconds lifetime)
  {
    const auto value = stamp(sample);
    return value > 0 && ros_now >= value && ros_now - value <= lifetime.count() &&
      now - received <= lifetime;
  }

  bool fresh_stop(Steady::time_point now, int64_t ros_now) const
  {
    return stop_ && stop_->robot_id == robot_ && stop_->meta.schema_version == 2 &&
      stop_->meta.valid && stop_->meta.source_id == "a4_safety_gate" &&
      stop_->meta.revision > 0 && !stop_->meta.source_session_id.empty() &&
      stamp(stop_->meta.header.stamp) >= start_stamp_ &&
      stop_->state == Actuation::STOPPED && fresh(stop_->meta.header.stamp, stop_received_, ros_now, now, 300ms);
  }

  bool fresh_localization(Steady::time_point now, int64_t ros_now) const
  {
    return localization_ && localization_->robot_id == robot_ && localization_->meta.schema_version == 1 &&
      localization_->meta.valid && localization_->meta.source_id == "b2_localization_supervisor" &&
      localization_->meta.revision > 0 && !localization_->meta.source_session_id.empty() &&
      localization_->state == Health::OK &&
      estimate_ && estimate_->header.frame_id == "map" &&
      stamp(localization_->meta.header.stamp) >= stamp(estimate_->header.stamp) &&
      fresh(localization_->meta.header.stamp, health_received_, ros_now, now, 1s) &&
      fresh(estimate_->header.stamp, estimate_received_, ros_now, now, 500ms);
  }

  BT::NodeStatus failure(const char * message) const
  {
    RCLCPP_WARN(node_->get_logger(), "Wait pose: %s", message);
    return BT::NodeStatus::FAILURE;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<Actuation>::SharedPtr actuation_;
  rclcpp::Subscription<Health>::SharedPtr health_;
  rclcpp::Subscription<Estimate>::SharedPtr pose_;
  rclcpp::Client<Empty>::SharedPtr refresh_;
  std::string robot_;
  Actuation::ConstSharedPtr stop_;
  Health::ConstSharedPtr localization_;
  Estimate::ConstSharedPtr estimate_;
  Steady::time_point stop_received_{}, health_received_{}, estimate_received_{}, deadline_{}, next_update_{};
  geometry_msgs::msg::Pose target_;
  int64_t start_stamp_{0}, last_sample_stamp_{0};
  std::optional<int64_t> request_id_;
  unsigned int update_count_{0};
};
}  // namespace ax_navigation

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<ax_navigation::VerifyWaitingPose>("VerifyWaitingPose");
  factory.registerNodeType<ax_navigation::WaitingApproachPose>("WaitingApproachPose");
}
