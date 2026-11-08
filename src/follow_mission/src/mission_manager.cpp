/**
 * @file mission_manager.cpp
 * @brief Mission state machine for the autonomous human-follow drone.
 *
 *   IDLE -start-> TAKEOFF -> TRANSIT -> DESCEND -> FOLLOW <-> ORBIT
 *                                                  |  ^
 *                              target stale (1 s)  v  | target back
 *                                                 LOST -15 s-> SEARCH
 *   any airborne state -return-> RETURN -> LANDING -> IDLE
 *
 * Setpoints (position + velocity feed-forward + yaw) go to control_node on
 * /control/trajectory at 20 Hz; control_node owns the PX4 offboard heartbeat
 * and hovers if this node stalls for 500 ms. Arm/offboard/land go through
 * command_node. The gimbal is driven directly with PX4 gimbal-manager
 * VehicleCommands.
 *
 * Until the Phase 3 planner exists, TRANSIT/RETURN/SEARCH fly at
 * transit_alt_m (above the tallest building) and only change altitude
 * vertically or directly over the target, which is always street.
 *
 * Subscriptions:
 *   /fmu/out/vehicle_local_position_v1   px4_msgs/VehicleLocalPosition
 *   /fmu/out/vehicle_status_v1           px4_msgs/VehicleStatus
 *   /fmu/out/vehicle_land_detected       px4_msgs/VehicleLandDetected
 *   <target_topic>                       follow_msgs/TargetState (NED, PX4 local)
 * Publications:
 *   /control/trajectory                  px4_msgs/TrajectorySetpoint
 *   /command/{arm,offboard,land}         std_msgs
 *   /fmu/in/vehicle_command              px4_msgs/VehicleCommand (gimbal)
 *   /mission/state                       follow_msgs/MissionState (10 Hz)
 * Services:
 *   /mission/start, /mission/return      std_srvs/Trigger
 */

#include <chrono>
#include <cmath>
#include <string>

#include <follow_msgs/msg/mission_state.hpp>
#include <follow_msgs/msg/target_state.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "follow_mission/motion.hpp"

using namespace std::chrono_literals;
using follow_msgs::msg::MissionState;
using follow_msgs::msg::TargetState;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleStatus;
namespace fm = follow_mission;

namespace {
constexpr double kDt = 0.05;  // 20 Hz control tick
constexpr uint8_t kSrcComponent = 191;  // MAVLink onboard computer
constexpr uint16_t kCmdGimbalPitchYaw = 1000;
constexpr uint16_t kCmdGimbalConfigure = 1001;

const char *state_name(uint8_t s) {
  switch (s) {
    case MissionState::IDLE: return "IDLE";
    case MissionState::TAKEOFF: return "TAKEOFF";
    case MissionState::TRANSIT: return "TRANSIT";
    case MissionState::DESCEND: return "DESCEND";
    case MissionState::FOLLOW: return "FOLLOW";
    case MissionState::ORBIT: return "ORBIT";
    case MissionState::LOST: return "LOST";
    case MissionState::SEARCH: return "SEARCH";
    case MissionState::RETURN: return "RETURN";
    case MissionState::LANDING: return "LANDING";
  }
  return "?";
}
}  // namespace

class MissionManager : public rclcpp::Node {
 public:
  MissionManager()
      : Node("mission_manager"),
        ref_(declare_parameter("max_speed_mps", 8.0), declare_parameter("max_accel_mps2", 2.5),
             declare_parameter("ref_kp", 0.8), declare_parameter("ref_max_lead_m", 6.0)) {
    takeoff_alt_ = declare_parameter("takeoff_alt_m", 5.0);
    transit_alt_ = declare_parameter("transit_alt_m", 45.0);
    follow_dist_ = declare_parameter("follow_distance_m", 6.0);
    follow_alt_ = declare_parameter("follow_alt_m", 5.0);
    follow_speed_ = declare_parameter("follow_max_speed_mps", 8.0);
    orbit_speed_ = declare_parameter("orbit_speed_mps", 1.5);
    stop_speed_ = declare_parameter("stop_speed_mps", 0.3);
    resume_speed_ = declare_parameter("resume_speed_mps", 0.6);
    stop_time_ = declare_parameter("stop_time_s", 2.0);
    target_timeout_ = declare_parameter("target_timeout_s", 1.0);
    lost_timeout_ = declare_parameter("lost_timeout_s", 15.0);
    search_r0_ = declare_parameter("search_start_radius_m", 5.0);
    search_spacing_ = declare_parameter("search_spacing_m", 15.0);
    search_max_r_ = declare_parameter("search_max_radius_m", 120.0);
    search_speed_ = declare_parameter("search_speed_mps", 5.0);
    yaw_rate_ = declare_parameter("yaw_rate_dps", 90.0) * M_PI / 180.0;
    gimbal_yaw_limit_ = declare_parameter("gimbal_yaw_limit_deg", 20.0);
    home_ = {declare_parameter("home_n", 0.0), declare_parameter("home_e", 0.0), 0.0};
    const auto target_topic = declare_parameter<std::string>("target_topic", "/target/ground_truth");

    const auto px4_qos = rclcpp::QoS(rclcpp::SensorDataQoS());
    lpos_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        "/fmu/out/vehicle_local_position_v1", px4_qos, [this](px4_msgs::msg::VehicleLocalPosition::SharedPtr m) {
          veh_ = {m->x, m->y, m->z};
          heading_ = m->heading;
          lpos_valid_ = m->xy_valid && m->z_valid;
        });
    status_sub_ = create_subscription<VehicleStatus>(
        "/fmu/out/vehicle_status_v1", px4_qos, [this](VehicleStatus::SharedPtr m) {
          armed_ = m->arming_state == VehicleStatus::ARMING_STATE_ARMED;
          nav_state_ = m->nav_state;
        });
    land_sub_ = create_subscription<px4_msgs::msg::VehicleLandDetected>(
        "/fmu/out/vehicle_land_detected", px4_qos,
        [this](px4_msgs::msg::VehicleLandDetected::SharedPtr m) { landed_ = m->landed; });
    target_sub_ = create_subscription<TargetState>(target_topic, 10, [this](TargetState::SharedPtr m) {
      target_ = {m->position[0], m->position[1], m->position[2]};
      target_vel_ = {m->velocity[0], m->velocity[1], 0.0};
      target_rx_ = now();
      have_target_ = true;
    });

    traj_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>("/control/trajectory", px4_qos);
    arm_pub_ = create_publisher<std_msgs::msg::Bool>("/command/arm", 10);
    offboard_pub_ = create_publisher<std_msgs::msg::Bool>("/command/offboard", 10);
    land_pub_ = create_publisher<std_msgs::msg::Empty>("/command/land", 10);
    vcmd_pub_ = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", px4_qos);
    state_pub_ = create_publisher<MissionState>("/mission/state", 10);

    start_srv_ = create_service<std_srvs::srv::Trigger>(
        "/mission/start", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                                 std_srvs::srv::Trigger::Response::SharedPtr res) { on_start(res); });
    return_srv_ = create_service<std_srvs::srv::Trigger>(
        "/mission/return", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                                  std_srvs::srv::Trigger::Response::SharedPtr res) { on_return(res); });

    tick_timer_ = create_wall_timer(50ms, [this]() { tick(); });
    state_timer_ = create_wall_timer(100ms, [this]() { publish_state(); });
    gimbal_timer_ = create_wall_timer(100ms, [this]() { update_gimbal(); });
    RCLCPP_INFO(get_logger(), "mission_manager ready (target: %s)", target_topic.c_str());
  }

 private:
  // ---------------------------------------------------------------- commands
  void on_start(std_srvs::srv::Trigger::Response::SharedPtr res) {
    if (state_ != MissionState::IDLE) {
      res->success = false;
      res->message = std::string("mission already running (") + state_name(state_) + ")";
    } else if (!lpos_valid_) {
      res->success = false;
      res->message = "no valid local position from PX4";
    } else if (!landed_) {
      res->success = false;
      res->message = "vehicle is not landed";
    } else if (!target_valid()) {
      res->success = false;
      res->message = "no target position";
    } else {
      takeoff_xy_ = veh_;
      ref_.reset(veh_);
      yaw_sp_ = heading_;
      offboard_sent_ = false;
      transition(MissionState::TAKEOFF, "start requested");
      res->success = true;
      res->message = "taking off";
    }
    RCLCPP_INFO(get_logger(), "start: %s", res->message.c_str());
  }

  void on_return(std_srvs::srv::Trigger::Response::SharedPtr res) {
    if (state_ == MissionState::IDLE || state_ == MissionState::LANDING) {
      res->success = false;
      res->message = std::string("nothing to return from (") + state_name(state_) + ")";
    } else {
      return_phase_ = 0;
      transition(MissionState::RETURN, "return requested");
      res->success = true;
      res->message = "returning home";
    }
    RCLCPP_INFO(get_logger(), "return: %s", res->message.c_str());
  }

  // ------------------------------------------------------------------- tick
  void tick() {
    const bool tgt_ok = target_valid();
    update_target_motion(tgt_ok);

    if (airborne_state() && offboard_seen_ && nav_state_ != VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
      // Pilot/failsafe took over: never fight it.
      transition(MissionState::IDLE, "PX4 left offboard (nav_state " + std::to_string(nav_state_) +
                                         ") - mission aborted");
      return;
    }

    fm::Vec3 goal = ref_.pos();
    fm::Vec3 goal_vel{};
    double yaw_goal = yaw_sp_;
    ref_.set_v_max(follow_speed_);

    switch (state_) {
      case MissionState::IDLE:
        return;  // no setpoints: control_node stays idle

      case MissionState::TAKEOFF: {
        goal = {takeoff_xy_.x, takeoff_xy_.y, -takeoff_alt_};
        if (since_transition() > 1.0 && !offboard_sent_) {
          // PX4 needs a setpoint stream before it accepts offboard.
          offboard_pub_->publish(std_msgs::msg::Bool().set__data(true));
          arm_pub_->publish(std_msgs::msg::Bool().set__data(true));
          offboard_sent_ = true;
        }
        if (offboard_sent_ && since_transition() > 6.0 && !armed_) {
          transition(MissionState::IDLE, "arming failed - check PX4 preflight");
          return;
        }
        if (nav_state_ == VehicleStatus::NAVIGATION_STATE_OFFBOARD) offboard_seen_ = true;
        if (armed_ && -veh_.z > takeoff_alt_ - 0.5) {
          transit_phase_ = 0;
          transition(MissionState::TRANSIT, "takeoff complete");
        }
        break;
      }

      case MissionState::TRANSIT: {
        if (!tgt_ok) {
          enter_lost();
          break;
        }
        yaw_goal = fm::bearing(veh_, target_);
        if (transit_phase_ == 0) {  // climb vertically above everything
          goal = {veh_.x, veh_.y, -transit_alt_};
          if (-veh_.z > transit_alt_ - 1.0) transit_phase_ = 1;
        } else {  // cruise to above the target, tracking its motion
          goal = {target_.x, target_.y, -transit_alt_};
          goal_vel = target_vel_;
          if ((veh_ - goal).norm_xy() < 3.0) {
            approach_bearing_ = fm::bearing(target_, takeoff_xy_);
            transition(MissionState::DESCEND, "above target");
          }
        }
        break;
      }

      case MissionState::DESCEND: {
        if (!tgt_ok) {
          enter_lost();
          break;
        }
        // Descend onto the leash point behind the target (opposite its motion,
        // else the side we approached from).
        goal = fm::follow_point(target_, veh_, follow_dist_, follow_alt_, fallback_bearing());
        goal_vel = target_vel_;
        yaw_goal = fm::bearing(veh_, target_);
        if ((veh_ - goal).norm() < 1.5) transition(MissionState::FOLLOW, "at follow distance");
        break;
      }

      case MissionState::FOLLOW: {
        if (!tgt_ok) {
          enter_lost();
          break;
        }
        goal = fm::follow_point(target_, veh_, follow_dist_, follow_alt_, fallback_bearing());
        goal_vel = target_vel_;
        yaw_goal = fm::bearing(veh_, target_);
        if (stopped_for_ > stop_time_) {
          orbit_angle_ = fm::bearing(target_, veh_);
          transition(MissionState::ORBIT, "target stopped");
        }
        break;
      }

      case MissionState::ORBIT: {
        if (!tgt_ok) {
          enter_lost();
          break;
        }
        orbit_angle_ = fm::wrap_pi(orbit_angle_ + orbit_speed_ / follow_dist_ * kDt);
        goal = fm::orbit_point(target_, follow_dist_, orbit_angle_, follow_alt_);
        // Tangential feed-forward (counter-clockwise seen from above in NED: +angle)
        goal_vel = {-orbit_speed_ * std::sin(orbit_angle_), orbit_speed_ * std::cos(orbit_angle_), 0.0};
        yaw_goal = fm::bearing(veh_, target_);
        if (target_speed_ > resume_speed_) transition(MissionState::FOLLOW, "target moving");
        break;
      }

      case MissionState::LOST: {
        if (tgt_ok) {
          transition(MissionState::FOLLOW, "target reacquired");
          break;
        }
        goal = lost_hold_;
        yaw_goal = fm::bearing(veh_, target_);
        if (since_transition() > lost_timeout_) {
          search_center_ = target_;
          search_angle_ = 0.0;
          search_phase_ = 0;
          transition(MissionState::SEARCH, "target lost " + std::to_string(int(lost_timeout_)) + " s");
        }
        break;
      }

      case MissionState::SEARCH: {
        if (tgt_ok) {
          approach_bearing_ = fm::bearing(target_, veh_);
          transition(MissionState::DESCEND, "target found");
          break;
        }
        ref_.set_v_max(search_speed_);
        yaw_goal = fm::bearing(veh_, search_center_);
        if (search_phase_ == 0) {  // climb above everything first
          goal = {veh_.x, veh_.y, -transit_alt_};
          if (-veh_.z > transit_alt_ - 1.0) search_phase_ = 1;
        } else {  // expanding spiral, holding the outer ring once reached
          const double r = search_r0_ + search_spacing_ * search_angle_ / (2 * M_PI);
          search_angle_ = r < search_max_r_
                              ? fm::spiral_step(search_angle_, search_r0_, search_spacing_, search_speed_, kDt)
                              : search_angle_ + search_speed_ * kDt / search_max_r_;
          goal = fm::orbit_point(search_center_, std::min(r, search_max_r_), search_angle_, 0.0);
          goal.z = -transit_alt_;
        }
        break;
      }

      case MissionState::RETURN: {
        ref_.set_v_max(follow_speed_);
        yaw_goal = fm::bearing(veh_, home_);
        if (return_phase_ == 0) {  // climb vertically
          goal = {veh_.x, veh_.y, -transit_alt_};
          if (-veh_.z > transit_alt_ - 1.0) return_phase_ = 1;
        } else if (return_phase_ == 1) {  // cruise home
          goal = {home_.x, home_.y, -transit_alt_};
          if ((veh_ - goal).norm_xy() < 1.5) return_phase_ = 2;
        } else {  // descend over the pad, then hand over to PX4 land
          goal = {home_.x, home_.y, -3.0};
          if (-veh_.z < 3.5) {
            land_pub_->publish(std_msgs::msg::Empty());
            transition(MissionState::LANDING, "over pad, landing");
          }
        }
        break;
      }

      case MissionState::LANDING:
        if (landed_ && !armed_) transition(MissionState::IDLE, "landed and disarmed");
        return;  // PX4 auto-land owns the vehicle
    }

    if (nav_state_ == VehicleStatus::NAVIGATION_STATE_OFFBOARD) offboard_seen_ = true;
    ref_.step(goal, goal_vel, veh_, kDt);
    yaw_sp_ = fm::step_yaw(yaw_sp_, yaw_goal, yaw_rate_, kDt);
    publish_setpoint();
  }

  // --------------------------------------------------------------- helpers
  bool target_valid() const {
    return have_target_ && (now() - target_rx_).seconds() < target_timeout_;
  }

  void update_target_motion(bool tgt_ok) {
    if (!tgt_ok) return;
    target_speed_ = 0.8 * target_speed_ + 0.2 * target_vel_.norm_xy();
    stopped_for_ = target_speed_ < stop_speed_ ? stopped_for_ + kDt : 0.0;
  }

  double fallback_bearing() const {
    // Behind the target when it moves, else the side we approached from.
    return target_vel_.norm_xy() > stop_speed_ ? std::atan2(-target_vel_.y, -target_vel_.x)
                                               : approach_bearing_;
  }

  void enter_lost() {
    lost_hold_ = {veh_.x, veh_.y, veh_.z};
    transition(MissionState::LOST, "target position stale");
  }

  bool airborne_state() const {
    return state_ != MissionState::IDLE && state_ != MissionState::LANDING && state_ != MissionState::TAKEOFF;
  }

  double since_transition() const { return (now() - state_since_).seconds(); }

  void transition(uint8_t s, const std::string &why) {
    RCLCPP_INFO(get_logger(), "%s -> %s: %s", state_name(state_), state_name(s), why.c_str());
    if (s == MissionState::IDLE) offboard_seen_ = false;
    state_ = s;
    state_since_ = now();
    message_ = why;
  }

  void publish_setpoint() {
    px4_msgs::msg::TrajectorySetpoint sp;
    sp.timestamp = now().nanoseconds() / 1000;
    const auto &p = ref_.pos();
    const auto &v = ref_.vel();
    sp.position = {float(p.x), float(p.y), float(p.z)};
    sp.velocity = {float(v.x), float(v.y), float(v.z)};
    sp.acceleration = {NAN, NAN, NAN};
    sp.jerk = {NAN, NAN, NAN};
    sp.yaw = float(yaw_sp_);
    sp.yawspeed = NAN;
    traj_pub_->publish(sp);
  }

  void send_vehicle_command(uint16_t cmd, float p1, float p2, float p3 = NAN, float p4 = NAN,
                            float p5 = 0.f, float p7 = 0.f) {
    VehicleCommand c;
    c.timestamp = now().nanoseconds() / 1000;
    c.command = cmd;
    c.param1 = p1;
    c.param2 = p2;
    c.param3 = p3;
    c.param4 = p4;
    c.param5 = p5;
    c.param7 = p7;
    c.target_system = 1;
    c.target_component = 1;
    c.source_system = 1;
    c.source_component = kSrcComponent;
    c.from_external = true;
    vcmd_pub_->publish(c);
  }

  void update_gimbal() {
    if (state_ == MissionState::IDLE || state_ == MissionState::LANDING) return;
    // (Re)claim primary control every 2 s: PX4 auto modes take it over.
    if (++gimbal_ticks_ % 20 == 1) send_vehicle_command(kCmdGimbalConfigure, 1, kSrcComponent, -1, -1);

    double pitch = -15.0, yaw = 0.0;  // cruise: look ahead and slightly down
    if (state_ == MissionState::DESCEND || state_ == MissionState::FOLLOW || state_ == MissionState::ORBIT ||
        state_ == MissionState::LOST) {
      const auto a = fm::gimbal_to(veh_, heading_, target_, gimbal_yaw_limit_);
      pitch = a.pitch_deg;
      yaw = a.yaw_deg;
    } else if (state_ == MissionState::SEARCH) {
      pitch = fm::gimbal_to(veh_, heading_, search_center_, gimbal_yaw_limit_).pitch_deg;
    }
    // flags 0: yaw relative to the vehicle (follow mode)
    send_vehicle_command(kCmdGimbalPitchYaw, float(pitch), float(yaw), NAN, NAN, 0.f);
  }

  void publish_state() {
    MissionState m;
    m.header.stamp = now();
    m.header.frame_id = "ned_home";
    m.state = state_;
    m.state_name = state_name(state_);
    m.target_valid = target_valid();
    m.target_age_s = have_target_ ? float((now() - target_rx_).seconds()) : -1.f;
    m.target_distance_m = have_target_ ? float((target_ - veh_).norm_xy()) : -1.f;
    m.target_speed_mps = float(target_speed_);
    m.target_position = {float(target_.x), float(target_.y), float(target_.z)};
    const auto &p = ref_.pos();
    m.setpoint_position = {float(p.x), float(p.y), float(p.z)};
    m.setpoint_yaw = float(yaw_sp_);
    m.message = message_;
    state_pub_->publish(m);
  }

  // ----------------------------------------------------------------- state
  fm::Reference ref_;
  double takeoff_alt_, transit_alt_, follow_dist_, follow_alt_, follow_speed_, orbit_speed_;
  double stop_speed_, resume_speed_, stop_time_, target_timeout_, lost_timeout_;
  double search_r0_, search_spacing_, search_max_r_, search_speed_, yaw_rate_, gimbal_yaw_limit_;
  fm::Vec3 home_;

  fm::Vec3 veh_{};
  double heading_{0};
  bool lpos_valid_{false}, armed_{false}, landed_{true};
  uint8_t nav_state_{0};

  fm::Vec3 target_{}, target_vel_{};
  rclcpp::Time target_rx_{0, 0, RCL_ROS_TIME};
  bool have_target_{false};
  double target_speed_{0}, stopped_for_{0};

  uint8_t state_{MissionState::IDLE};
  rclcpp::Time state_since_{0, 0, RCL_ROS_TIME};
  std::string message_{"waiting for start"};
  bool offboard_sent_{false}, offboard_seen_{false};
  int transit_phase_{0}, search_phase_{0}, return_phase_{0};
  fm::Vec3 takeoff_xy_{}, lost_hold_{}, search_center_{};
  double yaw_sp_{0}, orbit_angle_{0}, search_angle_{0}, approach_bearing_{0};
  unsigned gimbal_ticks_{0};

  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr lpos_sub_;
  rclcpp::Subscription<VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_sub_;
  rclcpp::Subscription<TargetState>::SharedPtr target_sub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr traj_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr arm_pub_, offboard_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr land_pub_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr vcmd_pub_;
  rclcpp::Publisher<MissionState>::SharedPtr state_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_, return_srv_;
  rclcpp::TimerBase::SharedPtr tick_timer_, state_timer_, gimbal_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionManager>());
  rclcpp::shutdown();
  return 0;
}
