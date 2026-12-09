// A4 보호 팔 Action: 검증된 범위 검사 + A3 명령 허가 확인 후 A2 Action 전달.
// 실제 A3가 없거나 상태가 불명확하면 실행하지 않는다.


#include "ax_safety/a4/protected_arm_server.hpp"
#include <ax_interfaces/msg/result_status.hpp>
#include <ax_interfaces/action/execute_local_task.hpp>
#include <openssl/sha.h>
#include <chrono>
#include <cmath>
#include <functional>
#include <iomanip>
#include <random>
#include <sstream>
#include <algorithm>
#include <cctype>
#include <unordered_set>
#include <utility>
#include <time.h>

using namespace std::chrono_literals;
using namespace std::placeholders;
namespace {
double boot_now() {
  struct timespec ts{};
  clock_gettime(CLOCK_BOOTTIME, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}
// ROS callback 안에서 블로킹하지 않고 lease·controller 응답의 경과 시간을 측정한다.


double seconds(double t) {
  return std::max(0.0, boot_now() - t);
}
// 매 lease 요청을 구분하기 위한 임시 request id를 만든다.


std::string unique_id() {
  std::random_device rd; std::mt19937_64 rng(rd());
  std::ostringstream out; out << std::hex << rng() << rng(); return out.str();
}
// C authority 목표에 필요한 16바이트 hex goal id 형식만 허용한다.


bool is_goal_id(const std::string &value) {
  if (value.size() != 32) return false;
  return std::all_of(value.begin(), value.end(), [](unsigned char c) {
    return std::isdigit(c) || (c >= 'a' && c <= 'f');
  });
}
constexpr double kRenewalLeadS = 0.25;
constexpr double kMinRenewalIntervalS = 0.05;
constexpr double kStopFeedbackTtlS = 0.3;
constexpr double kMaxActuationClockLeadS = 0.05;
constexpr std::size_t kMaxStopObservations = 64;
}

ProtectedArmServer::ProtectedArmServer() : Node("a4_protected_arm_server") {
  // 기본은 비활성화이며, 관절 한계와 A3 lease 경로가 검증된 시험에서만 명시적으로 활성화한다.


  robot_ = declare_parameter<std::string>("robot_id", "robot_1");
  enabled_ = declare_parameter<bool>("enable_simulation_arm", false);
  joint_names_ = declare_parameter<std::vector<std::string>>(
      "arm_joint_names", std::vector<std::string>{});
  mins_ = declare_parameter<std::vector<double>>(
      "arm_position_min_rad", std::vector<double>{});
  maxs_ = declare_parameter<std::vector<double>>(
      "arm_position_max_rad", std::vector<double>{});
  max_velocities_ = declare_parameter<std::vector<double>>(
      "arm_max_velocity_rad_s", std::vector<double>{});
  max_accelerations_ = declare_parameter<std::vector<double>>(
      "arm_max_acceleration_rad_s2", std::vector<double>{});
  stop_joint_threshold_ = declare_parameter<double>("stop_joint_threshold_rad_s", 0.01);
  stop_hold_s_ = declare_parameter<double>("stop_hold_s", 0.5);
  stop_confirm_timeout_ = declare_parameter<double>("arm_stop_confirm_timeout_s", 1.0);
  pose_tolerance_ = declare_parameter<double>("arm_pose_tolerance_rad", 0.04);
  const auto base = "/ax/" + robot_;
  // A2 controller action, A3 lease service, A4 상태 토픽은 같은 robot namespace를 사용한다.


  action_path_ = declare_parameter<std::string>("controller_action",base+"/arm_controller/follow_joint_trajectory");
  controller_ = rclcpp_action::create_client<Controller>(this,action_path_);
  lease_ = create_client<Lease>(base+"/executor/lease/check_command");
  auto state_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  auto feedback_qos = rclcpp::SensorDataQoS();
  safety_sub_ = create_subscription<ax_interfaces::msg::SafetyState>(base+"/safety/state",state_qos,
      std::bind(&ProtectedArmServer::on_safety,this,_1));
  actuation_sub_ = create_subscription<ax_interfaces::msg::ActuationState>(base+"/safety/actuation_state",state_qos,
      std::bind(&ProtectedArmServer::on_actuation,this,_1));
  joints_sub_ = create_subscription<sensor_msgs::msg::JointState>(base+"/joint_states",feedback_qos,
      std::bind(&ProtectedArmServer::on_joint_state,this,_1));
  server_ = rclcpp_action::create_server<Action>(this,base+"/arm/execute_trajectory",
      std::bind(&ProtectedArmServer::on_goal,this,_1,_2),
      std::bind(&ProtectedArmServer::on_cancel,this,_1),
      std::bind(&ProtectedArmServer::on_accept,this,_1));
  timer_ = create_wall_timer(20ms,std::bind(&ProtectedArmServer::tick,this));
  RCLCPP_WARN(get_logger(),"ProtectedArmTrajectory requires validated joint limits and A3 lease. Default disabled.");
}

void ProtectedArmServer::on_safety(ax_interfaces::msg::SafetyState::SharedPtr m) {
  // 수신 시각은 ROS timestamp와 별개로 기록해 통신 단절 timeout도 감지한다.


  const auto &meta = m->meta;
  const double stamp = rclcpp::Time(meta.header.stamp, RCL_ROS_TIME).seconds();
  if (m->robot_id != robot_ || meta.schema_version != 1 || !meta.valid ||
      meta.source_id.empty() || meta.source_session_id.empty() || meta.revision == 0 ||
      !std::isfinite(stamp) || stamp <= 0.0) return;
  if (retired_safety_sessions_.count(meta.source_session_id) != 0) return;
  if (got_safety_ && meta.source_session_id != safety_session_)
    retired_safety_sessions_.insert(safety_session_);
  if (got_safety_ && meta.source_session_id == safety_session_ &&
      (meta.revision < safety_revision_ || stamp < safety_stamp_)) return;
  safety_=*m;
  safety_session_ = meta.source_session_id;
  safety_revision_ = meta.revision;
  safety_stamp_ = stamp;
  safety_received_=boot_now(); got_safety_=true;
}


void ProtectedArmServer::on_actuation(ax_interfaces::msg::ActuationState::SharedPtr m) {
  // 보호 팔은 Schema 2만 소비한다. Schema 1을 받아 arm_allowed를
  // 잘못 해석하지 않도록 robot/session/revision/timestamp도 함께 검증한다.
  const auto &meta = m->meta;
  const double stamp = rclcpp::Time(meta.header.stamp, RCL_ROS_TIME).seconds();
  if (m->robot_id != robot_ || meta.schema_version != 2 || !meta.valid ||
      meta.source_id.empty() || meta.source_session_id.empty() || meta.revision == 0 ||
      !std::isfinite(stamp) || stamp <= 0.0) return;
  const double sim_now = now().seconds();
  promote_actuation(sim_now);
  if (retired_actuation_sessions_.count(meta.source_session_id) != 0) return;
  if (got_actuation_ && meta.source_session_id != actuation_session_)
    retired_actuation_sessions_.insert(actuation_session_);
  if (got_actuation_ && meta.source_session_id == actuation_session_ &&
      (meta.revision < actuation_revision_ || stamp < actuation_stamp_)) return;
  if (m->arm_allowed && pending_actuation_ && meta.source_session_id == actuation_session_ &&
      (meta.revision < pending_actuation_->message->meta.revision ||
       stamp < pending_actuation_->stamp)) return;
  const double received = boot_now();
  const double lead = stamp - sim_now;
  // A slightly early grant cannot authorize movement. Preserve the original expiry of the last
  // usable grant until /clock catches up. Revocations and new sessions take effect immediately.
  if (got_actuation_ && actuation_.arm_allowed && m->arm_allowed &&
      meta.source_session_id == actuation_session_ && lead > 0 && lead <= kMaxActuationClockLeadS) {
    pending_actuation_ = ActuationObservation{std::move(m), stamp, received};
    return;
  }
  pending_actuation_.reset();
  accept_actuation(*m, stamp, received);
}
void ProtectedArmServer::accept_actuation(
    const ax_interfaces::msg::ActuationState &msg, double stamp, double received) {
  const auto &meta = msg.meta;
  actuation_ = msg;
  actuation_session_ = meta.source_session_id;
  actuation_revision_ = meta.revision;
  actuation_stamp_ = stamp;
  actuation_received_=received; got_actuation_=true;
}
void ProtectedArmServer::promote_actuation(double sim_now) {
  if (pending_actuation_ && pending_actuation_->stamp <= sim_now) {
    accept_actuation(*pending_actuation_->message, pending_actuation_->stamp,
                     pending_actuation_->received);
    pending_actuation_.reset();
  }
}
void ProtectedArmServer::on_joint_state(sensor_msgs::msg::JointState::SharedPtr m) {
  if (phase_ != Phase::WAIT_STOP_CONFIRM) return;
  const auto &header_stamp = m->header.stamp;
  const double stamp = header_stamp.sec + header_stamp.nanosec * 1e-9;
  const double sim_now = now().seconds();
  const double previous_stamp = stop_observations_.empty() ?
    stop_sample_stamp_ : stop_observations_.back().stamp;
  if (stamp <= 0.0 || header_stamp.nanosec >= 1000000000u || stamp <= previous_stamp ||
      std::abs(stamp - sim_now) > kStopFeedbackTtlS ||
      stop_observations_.size() >= kMaxStopObservations) {
    stable_stop_since_sim_.reset();
    stop_observations_.clear();
    return;
  }
  // A physical sample can arrive before its Gazebo clock tick. It cannot
  // establish a stop until the ROS clock reaches the sample's own stamp.
  stop_observations_.push_back({std::move(m), stamp, boot_now()});
}
bool ProtectedArmServer::safety_ready(std::string *why) {
  // 안전·구동 상태는 메시지 내용뿐 아니라 robot id, schema, revision, session,
  // 수신 경과 시간과 ROS timestamp를 모두 통과해야 최신 권한으로 인정한다.
  // arm_allowed가 false이면 실제 정지 여부와 무관하게 팔 명령을 거부한다.
  // 반대로 STOPPED 판정은 ActuationState를 만든 A4 게이트의 별도 상태다.
  // 아래 조건과 시간 한계는 기존 fail-closed 정책을 그대로 유지한다.
  // 이번 변경은 arm_allowed=true인데도 중단된 경우에도 어떤 조건이 거짓인지
  // 확인할 수 있도록 진단 이유만 세분화한다. 임계값을 늘리거나 검사를 생략하지 않는다.
  const auto fail = [why](const char *reason) {
    if (why != nullptr) *why = reason;
    return false;
  };
  const auto sim_time = now();
  promote_actuation(sim_time.seconds());
  if (!enabled_) return fail("ARM_DISABLED");
  if (!got_safety_) return fail("SAFETY_NOT_RECEIVED");
  if (!got_actuation_) return fail("ACTUATION_NOT_RECEIVED");
  if (seconds(safety_received_) > 0.5) return fail("SAFETY_RECEIPT_STALE");
  if (seconds(actuation_received_) > 0.3) return fail("ACTUATION_RECEIPT_STALE");
  if (!actuation_.meta.valid) return fail("ACTUATION_METADATA_INVALID");
  if (actuation_.meta.schema_version != 2) return fail("ACTUATION_SCHEMA_INVALID");
  if (actuation_.meta.source_id.empty()) return fail("ACTUATION_SOURCE_INVALID");
  if (!actuation_.meta.revision) return fail("ACTUATION_REVISION_INVALID");
  if (actuation_.meta.source_session_id.empty()) return fail("ACTUATION_SESSION_INVALID");
  if (actuation_.robot_id != robot_) return fail("ACTUATION_ROBOT_MISMATCH");
  if (!actuation_.arm_allowed) return fail("ARM_NOT_ALLOWED");
  if (!safety_.meta.valid) return fail("SAFETY_METADATA_INVALID");
  if (safety_.meta.schema_version != 1) return fail("SAFETY_SCHEMA_INVALID");
  if (safety_.meta.source_id.empty()) return fail("SAFETY_SOURCE_INVALID");
  if (!safety_.meta.revision) return fail("SAFETY_REVISION_INVALID");
  if (safety_.meta.source_session_id.empty()) return fail("SAFETY_SESSION_INVALID");
  if (safety_.robot_id != robot_) return fail("SAFETY_ROBOT_MISMATCH");
  if (safety_.level >= ax_interfaces::msg::SafetyState::STOP_REQUIRED)
    return fail("SAFETY_LEVEL_STOP_REQUIRED");
  const auto stamp = safety_.meta.header.stamp;
  const auto act_stamp = actuation_.meta.header.stamp;
  if (stamp.sec == 0 && stamp.nanosec == 0) return fail("SAFETY_STAMP_MISSING");
  if (act_stamp.sec == 0 && act_stamp.nanosec == 0) return fail("ACTUATION_STAMP_MISSING");
  double age = (sim_time-rclcpp::Time(stamp,RCL_ROS_TIME)).seconds();
  double act_age = (sim_time-rclcpp::Time(act_stamp,RCL_ROS_TIME)).seconds();
  if (!std::isfinite(age)) return fail("SAFETY_STAMP_NONFINITE");
  if (age < 0) return fail("SAFETY_STAMP_FUTURE");
  if (age > 0.5) return fail("SAFETY_STAMP_STALE");
  if (!std::isfinite(act_age)) return fail("ACTUATION_STAMP_NONFINITE");
  if (act_age < 0) return fail("ACTUATION_STAMP_FUTURE");
  if (act_age > 0.3) return fail("ACTUATION_STAMP_STALE");
  if (why != nullptr) why->clear();
  return true;
}
bool ProtectedArmServer::joints_at_target(const sensor_msgs::msg::JointState &joints) const {
  if (joints.name.empty() || joints.position.size() != joints.name.size() ||
      joints.velocity.size() != joints.name.size() || target_positions_.size() != joint_names_.size() ||
      !std::isfinite(pose_tolerance_) || pose_tolerance_ <= 0 ||
      !std::isfinite(stop_joint_threshold_) || stop_joint_threshold_ < 0) return false;

  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    const auto it = std::find(joints.name.begin(), joints.name.end(), joint_names_[i]);
    if (it == joints.name.end()) return false;
    const auto index = static_cast<std::size_t>(it - joints.name.begin());
    if (!std::isfinite(joints.position[index]) || !std::isfinite(joints.velocity[index]) ||
        !std::isfinite(target_positions_[i]) ||
        std::abs(joints.position[index] - target_positions_[i]) > pose_tolerance_ ||
        std::abs(joints.velocity[index]) > stop_joint_threshold_) return false;
  }
  return true;
}
bool ProtectedArmServer::actual_stop_confirmed(double sim_now) {
  const double now_boot = boot_now();
  while (!stop_observations_.empty() && stop_observations_.front().stamp <= sim_now) {
    const auto sample = std::move(stop_observations_.front());
    stop_observations_.pop_front();
    const bool evidence_gap = sample.stamp - stop_sample_stamp_ > kStopFeedbackTtlS ||
      sample.received - stop_sample_received_ > kStopFeedbackTtlS;
    stop_sample_stamp_ = sample.stamp;
    stop_sample_received_ = sample.received;
    if (sample.stamp < stop_confirm_sim_start_ || sim_now - sample.stamp > kStopFeedbackTtlS ||
        now_boot - sample.received > kStopFeedbackTtlS || !joints_at_target(*sample.joints)) {
      stable_stop_since_sim_.reset();
      continue;
    }
    if (!stable_stop_since_sim_ || evidence_gap) {
      stable_stop_since_sim_ = sample.stamp;
    }
  }

  // A pending sample cannot advance the stop interval. If it already reports
  // movement, invalidate the interval immediately.
  if (sim_now < stop_sample_stamp_ || sim_now - stop_sample_stamp_ > kStopFeedbackTtlS ||
      now_boot - stop_sample_received_ > kStopFeedbackTtlS ||
      std::any_of(stop_observations_.begin(), stop_observations_.end(),
                  [this](const auto &sample) { return !joints_at_target(*sample.joints); })) {
    stable_stop_since_sim_.reset();
  }
  return stable_stop_since_sim_ && stop_sample_stamp_ - *stable_stop_since_sim_ >= stop_hold_s_;
}
bool ProtectedArmServer::verify_trajectory(const Action::Goal &g, std::string &why) const {
  // 입력 vector 길이와 관절 계약을 먼저 맞춘 뒤 authority별 식별자 규칙을 검사한다.


  const std::size_t n = joint_names_.size();
  if (n==0 || n!=mins_.size() || n!=maxs_.size() || n!=max_velocities_.size() ||
      n!=max_accelerations_.size()) { why="ARM_LIMITS_NOT_VERIFIED"; return false; }
  if (g.request_id.empty() || g.execution_id.empty() ||
      (g.authority!=Action::Goal::AUTH_C_MANIPULATION &&
       g.authority!=Action::Goal::AUTH_A3_LOCAL_TASK)) {why="AUTHORITY_INVALID";return false;}
  if (g.authority==Action::Goal::AUTH_C_MANIPULATION &&
      (!is_goal_id(g.goal_id) || g.lease_generation==0)) {why="GOAL_MISMATCH";return false;}
  if (g.authority==Action::Goal::AUTH_A3_LOCAL_TASK &&
      (!g.goal_id.empty() || g.lease_generation!=0)) {why="AUTHORITY_INVALID";return false;}
  const auto &trajectory = g.trajectory;
  // A2 controller가 해석할 joint 이름·points·시간 순서를 고정해 비정상 trajectory를 막는다.


  if (trajectory.joint_names!=joint_names_ || trajectory.points.empty()) {
    why="JOINT_NAMES_OR_POINTS_INVALID";return false;
  }
  double previous_t=-1;
  for (std::size_t k=0;k<trajectory.points.size();++k) {
    const auto &p=trajectory.points[k];
    double t=p.time_from_start.sec+p.time_from_start.nanosec*1e-9;
    if (!std::isfinite(t) || t<=previous_t || t<=0 || p.positions.size()!=n ||
        (!p.velocities.empty() && p.velocities.size()!=n) ||
        (!p.accelerations.empty() && p.accelerations.size()!=n)) {
      why="TRAJECTORY_SHAPE_INVALID";return false;
    }
    for (std::size_t i=0;i<n;++i) {
      // 각 점의 위치/속도/가속도와 이전 점 사이의 추정 속도를 모두 한계 안에서 확인한다.


      if (!std::isfinite(p.positions[i]) || !std::isfinite(mins_[i]) ||
          !std::isfinite(maxs_[i]) || !std::isfinite(max_velocities_[i]) ||
          !std::isfinite(max_accelerations_[i]) ||
          mins_[i]>=maxs_[i] || max_velocities_[i]<=0 || max_accelerations_[i]<=0 ||
          p.positions[i]<mins_[i] || p.positions[i]>maxs_[i]) {
        why="JOINT_POSITION_LIMIT";return false;
      }
      if (!p.velocities.empty() && (!std::isfinite(p.velocities[i]) ||
                                    std::abs(p.velocities[i])>max_velocities_[i])) {
        why="JOINT_VELOCITY_LIMIT";return false;
      }
      if (!p.accelerations.empty() && (!std::isfinite(p.accelerations[i]) ||
                                       std::abs(p.accelerations[i])>max_accelerations_[i])) {
        why="JOINT_ACCELERATION_LIMIT";return false;
      }
      if (k>0) {
        const auto &q=trajectory.points[k-1];
        double estimated_velocity=(p.positions[i]-q.positions[i])/(t-previous_t);
        if (std::abs(estimated_velocity)>max_velocities_[i]) {
          why="JOINT_SEGMENT_SPEED_LIMIT";return false;
        }
      }
    }
    previous_t=t;
  }
  return true;
}
std::string ProtectedArmServer::digest_goal(const Action::Goal &g) const {
  // 동일 물리 명령을 동일 digest로 표현. 계약과 동일한 정규화 방식인지 A3와 최종 대조 필요.
  // 동일 목표 재전송을 식별할 수 있도록 authority와 모든 trajectory 값을 고정 순서로 직렬화한다.


  std::ostringstream out; out << std::setprecision(17);
  out << static_cast<int>(g.authority)<<'|'<<g.execution_id<<'|'<<g.goal_id<<'|'<<g.lease_generation<<'|';
  for (const auto &n:g.trajectory.joint_names) out << n << ',';
  for (const auto &p:g.trajectory.points) {
    out << p.time_from_start.sec << ':' << p.time_from_start.nanosec << '|';
    for (double v:p.positions) out << v << ',';
    out << '|'; for(double v:p.velocities) out << v << ',';
    out << '|'; for(double v:p.accelerations) out << v << ',';
  }
  auto data=out.str(); unsigned char md[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char*>(data.data()),data.size(),md);
  std::ostringstream hex;
  for(unsigned char b:md) hex<<std::hex<<std::setw(2)<<std::setfill('0')<<static_cast<int>(b);
  return hex.str();
}
rclcpp_action::GoalResponse ProtectedArmServer::on_goal(
    const rclcpp_action::GoalUUID&,std::shared_ptr<const Action::Goal> g) {
  // 실행 중 목표·안전 상태·trajectory 중 하나라도 불충족이면 action 자체를 수락하지 않는다.


  std::string why;
  if (pending_goal_ || active_ || !safety_ready(&why) || !verify_trajectory(*g,why)) {
    RCLCPP_WARN(get_logger(),"ProtectedArm rejected: %s",why.empty()?"SAFETY_OR_BUSY":why.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  pending_goal_=true;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}
rclcpp_action::CancelResponse ProtectedArmServer::on_cancel(std::shared_ptr<Handle> h) {
  // 현재 실행 중인 goal만 취소할 수 있게 해 다른 요청이 실행 상태를 바꾸지 못하게 한다.


  if (h==active_) {cancel_requested_=true;return rclcpp_action::CancelResponse::ACCEPT;}
  return rclcpp_action::CancelResponse::REJECT;
}
void ProtectedArmServer::on_accept(std::shared_ptr<Handle> h) {
  // 수락 직후에는 A2를 호출하지 않고 command digest를 만든 뒤 A3 ACCEPT lease부터 확인한다.


  pending_goal_=false; active_=h; current_=h->get_goal(); cancel_requested_=false;
  command_id_=current_->request_id;
  command_digest_=digest_goal(*current_);
  ask_lease(Lease::Request::ACCEPT);
  if (active_) phase_=Phase::WAIT_ACCEPT;
}
void ProtectedArmServer::ask_lease(uint8_t phase) {
  // A3 서버가 없거나 준비되지 않았으면 권한을 추측하지 않고 즉시 실패한다.


  if (!active_ || !lease_->service_is_ready()) { finish(false,"A3_LEASE_SERVER_UNAVAILABLE");return; }
  auto req=std::make_shared<Lease::Request>();
  req->request_id=unique_id(); req->robot_id=robot_; req->authority=current_->authority;
  req->execution_id=current_->execution_id; req->goal_id=current_->goal_id;
  req->lease_generation=current_->lease_generation;
  req->local_task_kind=current_->authority==Action::Goal::AUTH_A3_LOCAL_TASK ?
      ax_interfaces::action::ExecuteLocalTask::Goal::RETRACT_ARM : 0;
  req->phase=phase; req->command_source=Lease::Request::SOURCE_A4_ARM;
  req->command_id=command_id_; req->command_digest=command_digest_;
  request_start_=boot_now();
  // 이후 tick이 service_timeout_과 lease valid_for_s를 비교할 수 있도록 요청 시각을 고정한다.


  lease_future_=lease_->async_send_request(req).future.share();
  lease_pending_=true;
}
void ProtectedArmServer::start_controller() {
  // lease가 허용된 경우에만 A2 FollowJointTrajectory action을 비동기로 시작한다.


  if (!controller_->action_server_is_ready()) {finish(false,"A2_CONTROLLER_UNAVAILABLE");return;}
  Controller::Goal goal;
  goal.trajectory=current_->trajectory;
  target_positions_=goal.trajectory.points.back().positions;
  controller_goal_terminal_ = false;
  controller_future_=controller_->async_send_goal(goal);
  phase_=Phase::WAIT_CONTROLLER;
}
void ProtectedArmServer::finish(bool success,const std::string& reason,bool canceled) {
  // 모든 종료 경로는 controller 취소, action 결과 기록, 내부 포인터·phase 정리를 한 곳에서 수행한다.


  if (!active_) {phase_=Phase::IDLE; lease_pending_=false;return;}
  // result가 이미 도착한 terminal Goal에는 cancel을 보내지 않는다.
  // timer와 action result callback의 처리 순서가 경합할 수 있으므로, 아직 플래그가
  // false여도 result future가 준비된 경우 먼저 terminal로 기록한다.
  if (!controller_goal_terminal_ && result_future_.valid() &&
      result_future_.wait_for(0ms) == std::future_status::ready) {
    (void)result_future_.get();
    controller_goal_terminal_ = true;
  }
  if (controller_goal_ && !success && !controller_goal_terminal_) {
    try {
      controller_->async_cancel_goal(controller_goal_);
    } catch (const std::exception &e) {
      // 이미 종료된 Goal에 대한 cancel은 서버가 UnknownGoalHandleError를
      // 반환할 수 있다. 이때 보호 팔 서버 전체가 종료되지 않도록 실패를 기록하고
      // 상위 A4 action은 원래의 fail-closed 결과로 마무리한다.
      RCLCPP_WARN(get_logger(), "A4 controller cancel skipped after terminal race: %s", e.what());
    }
  }
  auto result=std::make_shared<Action::Result>();
  result->status.outcome=success?ax_interfaces::msg::ResultStatus::SUCCEEDED:
      (canceled?ax_interfaces::msg::ResultStatus::CANCELED:ax_interfaces::msg::ResultStatus::FAILED);
  result->status.error_code=success?"":reason;
  result->status.detail=reason;
  if (success) active_->succeed(result);
  else if (canceled) active_->canceled(result);
  else active_->abort(result);
  active_.reset(); current_.reset(); controller_goal_.reset();
  controller_goal_terminal_ = false;
  phase_=Phase::IDLE; lease_pending_=false; cancel_requested_=false;
  stable_stop_since_sim_.reset();
  stop_observations_.clear();
  stop_sample_stamp_=0.0; stop_sample_received_=0.0;
  stop_confirm_sim_start_=0.0;
  target_positions_.clear();
}
void ProtectedArmServer::tick() {
  // 20 ms timer에서 취소·안전 상태·lease·A2 future를 짧게 확인한다.
  // wait_for(0ms)를 사용해 ROS action callback을 블로킹하지 않는다.


  if (!active_) return;
  if (cancel_requested_) {finish(false,"CANCELED",true);return;}
  std::string safety_reason;
  if (!safety_ready(&safety_reason)) {
    RCLCPP_WARN(get_logger(), "A4 protected arm fail-closed stop: %s", safety_reason.c_str());
    finish(false,"SAFETY_STOP:" + safety_reason);return;
  }
  if (phase_==Phase::WAIT_ACCEPT) {
    if (!lease_pending_) return;
    // ACCEPT 응답이 늦으면 권한을 기다린 채 실행하지 않고 timeout으로 종료한다.


    if (seconds(request_start_)>service_timeout_) {finish(false,"A3_LEASE_TIMEOUT");return;}
    if (lease_future_.valid() && lease_future_.wait_for(0ms)==std::future_status::ready) {
      auto r=lease_future_.get(); lease_pending_=false;
      double age=seconds(request_start_);
      if (!r->allowed || r->valid_for_s<=0 || age>=r->valid_for_s || r->accept_record_id.empty()) {
        finish(false,r->reason_code.empty()?"LEASE_EXPIRED":r->reason_code);return;
      }
      permission_deadline_=request_start_ + r->valid_for_s;
      last_renew_=boot_now(); start_controller();
    }
    return;
  }
  if (phase_==Phase::WAIT_CONTROLLER) {
    // A2 action이 permission_deadline을 넘으면 controller가 늦게 시작해도 실행하지 않는다.


    if (boot_now()>=permission_deadline_) {finish(false,"LEASE_EXPIRED");return;}
    if (controller_future_.valid() && controller_future_.wait_for(0ms)==std::future_status::ready) {
      controller_goal_=controller_future_.get();
      if (!controller_goal_) {finish(false,"CONTROLLER_GOAL_REJECTED");return;}
      // async_get_result resolves via future. Poll instead of blocking action callback.
      result_future_=controller_->async_get_result(controller_goal_);
      phase_=Phase::EXECUTING;
    }
    return;
  }
  if (phase_==Phase::EXECUTING) {
    // 실행 중에도 lease 만료를 재확인하고, 주기적으로 A3 CONTINUE를 받아 권한을 갱신한다.


    if (boot_now()>=permission_deadline_) {finish(false,"LEASE_EXPIRED");return;}
    if (result_future_.valid() && result_future_.wait_for(0ms)==std::future_status::ready) {
      const auto wrapped=result_future_.get();
      controller_goal_terminal_ = true;
      bool succeeded=wrapped.code==rclcpp_action::ResultCode::SUCCEEDED &&
                     wrapped.result && wrapped.result->error_code==control_msgs::action::FollowJointTrajectory::Result::SUCCESSFUL;
      if (!succeeded) { finish(false,"ARM_CONTROLLER_FAILED");return; }
      phase_=Phase::WAIT_STOP_CONFIRM;
      stable_stop_since_sim_.reset();
      stop_confirm_start_=boot_now();
      stop_confirm_sim_start_=now().seconds();
      // D-06의 물리 정지 유지시간은 시뮬레이션 진행시간으로만 시작한다.
      // ROS 시간이 유효하지 않으면 정지 성공을 추정하지 않고 fail-closed로 끝낸다.
      if (!std::isfinite(stop_confirm_sim_start_) || stop_confirm_sim_start_ <= 0.0) {
        finish(false,"TIME_INVALID");
      }
      return;
    }
    if (lease_pending_) {
      if (seconds(continue_start_)>service_timeout_) {finish(false,"A3_CONTINUE_TIMEOUT");return;}
      if (lease_future_.valid() && lease_future_.wait_for(0ms)==std::future_status::ready) {
        auto r=lease_future_.get();lease_pending_=false;
        if (!r->allowed || r->valid_for_s<=0 || seconds(request_start_)>=r->valid_for_s) {
          finish(false,r->reason_code.empty()?"LEASE_REVOKED":r->reason_code);return;
        }
        permission_deadline_=request_start_ + r->valid_for_s;
        last_renew_=boot_now();
      }
    } else {
      const double now_boot = boot_now();
      const double since_renewal = now_boot - last_renew_;
      // The A3 grant can be shorter than the normal renewal period.
      const bool expires_soon = permission_deadline_ - now_boot <= kRenewalLeadS;
      if (since_renewal >= renewal_period_ ||
          (expires_soon && since_renewal >= kMinRenewalIntervalS)) {
        ask_lease(Lease::Request::CONTINUE);
        continue_start_ = request_start_;
      }
    }
  }
  if (phase_==Phase::WAIT_STOP_CONFIRM) {
    std::string safety_reason;
    if (!safety_ready(&safety_reason)) {
      RCLCPP_WARN(get_logger(), "A4 protected arm stop-confirmation gate failed: %s", safety_reason.c_str());
      finish(false,"SAFETY_STOP:" + safety_reason);return;
    }
    const double sim_now = now().seconds();
    // 정지 확인의 물리 시간은 ROS sim time으로 진행되어야 한다. 시계가
    // 역행하거나 유효하지 않으면 정지 성공을 만들어 내지 않고 차단한다.
    if (!std::isfinite(sim_now) || sim_now <= 0.0 || sim_now < stop_confirm_sim_start_) {
      finish(false,"TIME_INVALID");return;
    }
    // 제한시간은 통신·복구 대기의 계약 기준인 steady clock을 유지한다.
    if (seconds(stop_confirm_start_) > stop_confirm_timeout_) {
      finish(false,"ACTUATION_STOP_UNCONFIRMED");return;
    }
    if (actual_stop_confirmed(sim_now)) finish(true,"");
  }
}
int main(int argc,char **argv) {
  // ROS executor가 action callback, 상태 구독, 20 ms 안전 tick을 처리한다.


  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<ProtectedArmServer>());
  rclcpp::shutdown();return 0;
}
