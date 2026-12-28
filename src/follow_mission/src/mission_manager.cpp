/**
 * @file mission_manager.cpp
 * @brief Mission state machine for the autonomous human-follow drone.
 *
 *   IDLE -start-> TAKEOFF -> TRANSIT -> ACQUIRE -> FOLLOW <-> ORBIT
 *                               ^           |          |
 *                  camera lock  |      15 s |          | no camera lock (1 s)
 *   SEARCH <---------15 s------ | --- LOST <-----------+
 *   any airborne state -return-> RETURN -> LANDING -> IDLE
 *
 *   Operator flying commands (/mission/manual, e.g. by voice): take off and
 *   hover, go to an altitude, climb, turn, move. Any of them enters MANUAL,
 *   which holds the last commanded pose; FOLLOW goes back to TRANSIT.
 *   Stick input (/mission/stick, e.g. follow_teleop's key_flight) flies a
 *   velocity like a commercial drone: keys held fly it, let go and it brakes
 *   to a level hover and holds there. Touching the sticks in flight also
 *   enters MANUAL. It brakes for obstacles ahead and keeps the altitude limits.
 *
 * The target comes from perception: GPS-only until the camera locks on
 * (TargetState.source). TRANSIT only needs GPS; FOLLOW and ORBIT need the
 * camera. LOST / SEARCH timing is driven by the camera lock, or by the
 * estimate going stale altogether.
 *
 * Every move is map-aware (Phase 3):
 *  - known buildings come from follow_sim's city_map.yaml, inflated by a
 *    safety margin; the depth camera adds unmapped obstacles live;
 *  - goals are flown direct when the straight line is free, otherwise along
 *    a minimum-time A* path (planned on a worker thread) with a carrot;
 *  - follow/orbit points swing around buildings and keep a clear sight line
 *    to the person; the orbit reverses instead of entering a wall;
 *  - a blocked path ahead triggers a replan, and a block within the braking
 *    distance holds position until the new path arrives;
 *  - below rooftops, no fresh depth frame for depth_timeout_s holds position
 *    (camera unplugged, frames that cannot be placed), and start is refused.
 *
 * Safety (Phase 6): low battery starts RETURN by itself; RETURN stops short
 * of the pad, looks at it, and only lands once nobody is standing on it.
 *
 * Setpoints (position + velocity feed-forward + yaw) go to control_node on
 * /control/trajectory at 20 Hz; control_node owns the PX4 offboard heartbeat
 * and hovers if this node stalls for 500 ms. Arm/offboard/land go through
 * command_node. The gimbal is driven with PX4 gimbal-manager VehicleCommands.
 *
 * Subscriptions:
 *   /fmu/out/vehicle_local_position_v1   px4_msgs/VehicleLocalPosition
 *   /fmu/out/vehicle_attitude            px4_msgs/VehicleAttitude
 *   /fmu/out/vehicle_status_v1           px4_msgs/VehicleStatus
 *   /fmu/out/vehicle_land_detected       px4_msgs/VehicleLandDetected
 *   /fmu/out/battery_status_v1           px4_msgs/BatteryStatus
 *   /fmu/out/gimbal_device_attitude_status  px4_msgs/GimbalDeviceAttitudeStatus (depth camera on the gimbal)
 *   /fmu/out/home_position_v1            px4_msgs/HomePosition (home_from_px4)
 *   /perception/tracks                   follow_msgs/TrackArray (is the pad clear?)
 *   <depth_topic>, <depth_info_topic>    sensor_msgs/Image (32FC1 m or 16UC1 mm), CameraInfo
 *   /mission/stick                       geometry_msgs/Twist, body frame (x forward, y left,
 *                                        z up, angular.z left), m/s and rad/s; stale after
 *                                        stick_timeout_s, so a lost sender brakes to a hover
 *   <target_topic>                       follow_msgs/TargetState (NED, PX4 local; source says
 *                                        whether it is GPS-only or camera-confirmed)
 * Publications:
 *   /control/trajectory                  px4_msgs/TrajectorySetpoint
 *   /command/{arm,offboard,land}         std_msgs
 *   /fmu/in/vehicle_command              px4_msgs/VehicleCommand (gimbal)
 *   /mission/state                       follow_msgs/MissionState (10 Hz)
 *   /mission/path                        nav_msgs/Path (NED, on every new plan)
 *   /mission/sensed_obstacles            geometry_msgs/PoseArray (NED, 2 Hz): what the depth
 *                                        camera has added to the map, one point per column
 * Services:
 *   /mission/start, /mission/return      std_srvs/Trigger
 *   /mission/land                        std_srvs/Trigger: land where it is now (PX4 auto-land)
 *   /mission/hold                        std_srvs/SetBool: true holds position (the camera keeps
 *                                        watching the target), false carries on where it left off
 *   /mission/manual                      follow_msgs/ManualCommand: take off / altitude / climb /
 *                                        turn / move, or back to following (see the .srv)
 *
 * follow_distance_m and follow_alt_m can be changed in flight (ros2 param set,
 * or the dashboard); values outside kFollowDist / kFollowAlt are refused.
 */

#include <array>
#include <chrono>
#include <cstdio>
#include <cmath>
#include <future>
#include <memory>
#include <string>
#include <unordered_map>

#include <follow_msgs/msg/mission_state.hpp>
#include <follow_msgs/msg/target_state.hpp>
#include <follow_msgs/msg/track_array.hpp>
#include <follow_msgs/srv/manual_command.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/gimbal_device_attitude_status.hpp>
#include <px4_msgs/msg/home_position.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "follow_mission/camera_model.hpp"
#include "follow_mission/city_map.hpp"
#include "follow_mission/depth_mapper.hpp"
#include "follow_mission/motion.hpp"
#include "follow_mission/planner.hpp"
#include "follow_mission/standoff.hpp"

using namespace std::chrono_literals;
using follow_msgs::msg::MissionState;
using follow_msgs::msg::TargetState;
using ManualCommand = follow_msgs::srv::ManualCommand;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleStatus;
namespace fm = follow_mission;

namespace {
constexpr double kDt = 0.05;            // 20 Hz control tick
constexpr uint8_t kSrcComponent = 191;  // MAVLink onboard computer
constexpr uint16_t kCmdGimbalPitchYaw = 1000;
constexpr uint16_t kCmdGimbalConfigure = 1001;
constexpr double kMaxTravelYawErr = 0.6;  // rad: turn toward travel before moving
constexpr double kStickMargin = 3.0;      // m: keys brake this far short of an obstacle or limit
constexpr double kEscape = 4.0;           // m: may start inside occupied space, must leave within this
constexpr double kMinPathSpeed = 1.5;     // m/s: floor when slowing for corners, so a path always finishes
constexpr double kMaxPoseAge = 0.5;       // s: newest pose data may lag a depth frame by at most this
constexpr double kPx4SameClock = 0.1;     // s: PX4 stamps within this of their arrival are taken as they are
constexpr double kFollowDist[2] = {3.0, 25.0};  // m: limits for follow_distance_m changed in flight
constexpr double kFollowAlt[2] = {3.0, 40.0};   // m: limits for follow_alt_m changed in flight

const char *state_name(uint8_t s) {
  switch (s) {
    case MissionState::IDLE: return "IDLE";
    case MissionState::TAKEOFF: return "TAKEOFF";
    case MissionState::TRANSIT: return "TRANSIT";
    case MissionState::ACQUIRE: return "ACQUIRE";
    case MissionState::FOLLOW: return "FOLLOW";
    case MissionState::ORBIT: return "ORBIT";
    case MissionState::LOST: return "LOST";
    case MissionState::SEARCH: return "SEARCH";
    case MissionState::RETURN: return "RETURN";
    case MissionState::LANDING: return "LANDING";
    case MissionState::MANUAL: return "MANUAL";
  }
  return "?";
}

double steady_now() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

class MissionManager : public rclcpp::Node {
 public:
  MissionManager()
      : Node("mission_manager"),
        ref_(declare_parameter("max_speed_mps", 8.0), declare_parameter("max_accel_mps2", 2.5),
             declare_parameter("ref_kp", 0.8), declare_parameter("ref_max_lead_m", 6.0),
             declare_parameter("max_climb_mps", 3.0), declare_parameter("max_descent_mps", 1.5)) {
    max_speed_ = get_parameter("max_speed_mps").as_double();
    max_accel_ = get_parameter("max_accel_mps2").as_double();
    takeoff_alt_ = declare_parameter("takeoff_alt_m", 5.0);
    // Operator commands (MANUAL): altitude limits and the longest single move.
    manual_min_alt_ = declare_parameter("manual_min_alt_m", 2.0);
    manual_max_alt_ = declare_parameter("manual_max_alt_m", 50.0);
    manual_max_move_ = declare_parameter("manual_max_move_m", 50.0);
    // Stick (keyboard) flying: input older than this counts as let go; backward
    // and sideways speed, which the forward depth camera cannot check.
    stick_timeout_ = declare_parameter("stick_timeout_s", 0.3);
    stick_blind_speed_ = declare_parameter("stick_blind_speed_mps", 3.0);
    follow_dist_ = declare_parameter("follow_distance_m", 6.0);
    follow_alt_ = declare_parameter("follow_alt_m", 5.0);
    orbit_speed_ = declare_parameter("orbit_speed_mps", 1.5);
    stop_speed_ = declare_parameter("stop_speed_mps", 0.3);
    resume_speed_ = declare_parameter("resume_speed_mps", 0.6);
    stop_time_ = declare_parameter("stop_time_s", 2.0);
    target_timeout_ = declare_parameter("target_timeout_s", 1.0);
    visual_grace_ = declare_parameter("visual_grace_s", 1.0);
    lost_timeout_ = declare_parameter("lost_timeout_s", 15.0);
    search_r0_ = declare_parameter("search_start_radius_m", 5.0);
    search_spacing_ = declare_parameter("search_spacing_m", 15.0);
    search_max_r_ = declare_parameter("search_max_radius_m", 120.0);
    search_speed_ = declare_parameter("search_speed_mps", 5.0);
    yaw_rate_ = declare_parameter("yaw_rate_dps", 90.0) * M_PI / 180.0;
    gimbal_yaw_limit_ = declare_parameter("gimbal_yaw_limit_deg", 20.0);
    lookahead_ = declare_parameter("path_lookahead_m", 4.0);
    corner_tol_ = declare_parameter("path_corner_tolerance_m", 1.0);
    replan_period_ = declare_parameter("replan_period_s", 5.0);
    // Home (the pad): from PX4's home position, or fixed parameters (NED, PX4 local).
    home_from_px4_ = declare_parameter("home_from_px4", true);
    home_ = {declare_parameter("home_n", 0.0), declare_parameter("home_e", 0.0), 0.0};
    battery_return_ = declare_parameter("battery_return_fraction", 0.30);
    pad_check_dist_ = declare_parameter("pad_check_distance_m", 8.0);
    pad_clear_radius_ = declare_parameter("pad_clear_radius_m", 3.0);
    pad_clear_time_ = declare_parameter("pad_clear_time_s", 2.0);
    const auto target_topic = declare_parameter<std::string>("target_topic", "/target/estimate");
    const auto city_map_path = declare_parameter<std::string>("city_map", "");
    use_depth_ = declare_parameter("use_depth_camera", true);
    // Below rooftops, no depth frame mapped for this long means flying blind: hold.
    depth_timeout_ = declare_parameter("depth_timeout_s", 1.0);

    // Depth camera: topics, mount and range. Intrinsics come from camera_info.
    const auto depth_topic = declare_parameter<std::string>("depth_topic", "/follow/tracking_cam/depth_image");
    const auto depth_info_topic = declare_parameter<std::string>("depth_info_topic", "/follow/tracking_cam/camera_info");
    const auto mount = declare_parameter<std::string>("depth_mount", "gimbal");
    if (mount != "gimbal" && mount != "body")
      throw std::runtime_error("depth_mount must be 'gimbal' or 'body', not '" + mount + "'");
    cam_mount_.on_gimbal = mount == "gimbal";
    cam_mount_.gimbal_yaw_in_vehicle_frame = declare_parameter("gimbal_yaw_in_vehicle_frame", false);
    const auto off = declare_parameter<std::vector<double>>("camera_offset_frd", {0.0, 0.0, 0.14});
    if (off.size() != 3) throw std::runtime_error("camera_offset_frd needs 3 values (m, body FRD)");
    cam_mount_.offset_frd = {off[0], off[1], off[2]};
    depth_cfg_.max_range = declare_parameter("depth_max_range_m", depth_cfg_.max_range);
    depth_cfg_.min_range = declare_parameter("depth_min_range_m", depth_cfg_.min_range);
    depth_scale_16u_ = declare_parameter("depth_scale_16u", 0.001);

    // Below rooftops (everywhere, without a map) unmapped obstacles can appear:
    // fly no faster than the depth camera can stop for. <= 0 derives it from
    // the depth range: reaction latency, braking, and the obstacle margin.
    canyon_speed_ = declare_parameter("canyon_max_speed_mps", -1.0);
    if (canyon_speed_ <= 0.0)
      canyon_speed_ = std::min(max_speed_, fm::max_safe_speed(depth_cfg_.max_range, max_accel_, depth_cfg_.inflate,
                                                              declare_parameter("depth_reaction_s", 0.5)));

    // Known map + planner. Without a map file the grid starts empty around
    // home and only the depth camera fills it.
    fm::MapConfig mc;
    mc.res = declare_parameter("map_resolution_m", mc.res);
    mc.margin_xy = declare_parameter("map_margin_xy_m", mc.margin_xy);
    mc.margin_z = declare_parameter("map_margin_z_m", mc.margin_z);
    mc.floor_alt = declare_parameter("map_floor_alt_m", mc.floor_alt);
    mc.border = declare_parameter("map_border_m", mc.border);
    const fm::CityMap city = city_map_path.empty() ? fm::CityMap{} : fm::load_city_map(city_map_path);
    map_ = std::make_unique<fm::OccupancyMap>(fm::build_occupancy(city, mc));
    planner_ = std::make_unique<fm::TimeAStar>(*map_, fm::PlannerLimits{max_speed_, 3.0, 1.5});
    // Search spiral flies above every building plus margin.
    search_alt_ = std::max(declare_parameter("search_alt_m", 45.0), city.max_height + mc.margin_z + 2.0);
    // With no map nothing is known to be clear at any height: always the canyon speed.
    rooftop_alt_ = city.buildings.empty() ? mc.top_alt : city.max_height + mc.margin_z;

    const auto px4_qos = rclcpp::QoS(rclcpp::SensorDataQoS());
    lpos_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        "/fmu/out/vehicle_local_position_v1", px4_qos, [this](px4_msgs::msg::VehicleLocalPosition::SharedPtr m) {
          veh_ = {m->x, m->y, m->z};
          veh_vel_ = {m->vx, m->vy, m->vz};
          heading_ = m->heading;
          lpos_valid_ = m->xy_valid && m->z_valid;
          // PX4 stamps are on the ROS clock while UXRCE_DDS_SYNCT=1 (PX4 default);
          // the mappers cover the seconds PX4 takes to re-sync after a clock jump.
          if (lpos_valid_) pos_buf_.add(pos_clock_.to_ros(m->timestamp_sample * 1e-6, now().seconds()), veh_);
        });
    att_sub_ = create_subscription<px4_msgs::msg::VehicleAttitude>(
        "/fmu/out/vehicle_attitude", px4_qos, [this](px4_msgs::msg::VehicleAttitude::SharedPtr m) {
          q_ = {m->q[0], m->q[1], m->q[2], m->q[3]};
          have_att_ = true;
          att_buf_.add(att_clock_.to_ros(m->timestamp_sample * 1e-6, now().seconds()), q_);
        });
    gimbal_sub_ = create_subscription<px4_msgs::msg::GimbalDeviceAttitudeStatus>(
        "/fmu/out/gimbal_device_attitude_status", px4_qos,
        [this](px4_msgs::msg::GimbalDeviceAttitudeStatus::SharedPtr m) {
          gimbal_buf_.add(gimbal_clock_.to_ros(m->timestamp * 1e-6, now().seconds()),
                          {m->q[0], m->q[1], m->q[2], m->q[3]});
        });
    if (home_from_px4_) {
      home_sub_ = create_subscription<px4_msgs::msg::HomePosition>(
          "/fmu/out/home_position_v1", px4_qos, [this](px4_msgs::msg::HomePosition::SharedPtr m) {
            if (!m->valid_lpos) return;
            const fm::Vec3 h{m->x, m->y, 0.0};
            if (!have_home_ || (h - home_).norm_xy() > 0.5)
              RCLCPP_INFO(get_logger(), "home from PX4: N %.1f E %.1f", h.x, h.y);
            home_ = h;
            have_home_ = true;
          });
    }
    status_sub_ = create_subscription<VehicleStatus>(
        "/fmu/out/vehicle_status_v1", px4_qos, [this](VehicleStatus::SharedPtr m) {
          armed_ = m->arming_state == VehicleStatus::ARMING_STATE_ARMED;
          nav_state_ = m->nav_state;
        });
    battery_sub_ = create_subscription<px4_msgs::msg::BatteryStatus>(
        "/fmu/out/battery_status_v1", px4_qos, [this](px4_msgs::msg::BatteryStatus::SharedPtr m) {
          // A single dip must not abort the mission: smooth it.
          if (m->connected && m->remaining >= 0.f)
            battery_ = battery_ < 0.0 ? m->remaining : 0.95 * battery_ + 0.05 * m->remaining;
        });
    tracks_sub_ = create_subscription<follow_msgs::msg::TrackArray>(
        "/perception/tracks", 10, [this](follow_msgs::msg::TrackArray::SharedPtr m) {
          bool occupied = false;
          for (const auto &tr : m->tracks)
            occupied |= std::hypot(tr.position[0] - home_.x, tr.position[1] - home_.y) < pad_clear_radius_;
          pad_occupied_ = occupied;
          tracks_rx_ = now();
        });
    land_sub_ = create_subscription<px4_msgs::msg::VehicleLandDetected>(
        "/fmu/out/vehicle_land_detected", px4_qos,
        [this](px4_msgs::msg::VehicleLandDetected::SharedPtr m) { landed_ = m->landed; });
    target_sub_ = create_subscription<TargetState>(target_topic, 10, [this](TargetState::SharedPtr m) {
      target_ = {m->position[0], m->position[1], m->position[2]};
      target_vel_ = {m->velocity[0], m->velocity[1], 0.0};
      target_visual_ = m->source == TargetState::SOURCE_VISUAL || m->source == TargetState::SOURCE_TRUTH;
      target_rx_ = now();
      have_target_ = true;
    });
    if (use_depth_) {
      depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
          depth_topic, px4_qos, [this](sensor_msgs::msg::Image::SharedPtr m) { on_depth(*m); });
      depth_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
          depth_info_topic, px4_qos, [this](sensor_msgs::msg::CameraInfo::SharedPtr m) {
            const fm::Intrinsics k{int(m->width), int(m->height), m->k[0], m->k[4], m->k[2], m->k[5]};
            if (k.valid() && !depth_k_.valid())
              RCLCPP_INFO(get_logger(), "depth intrinsics: %dx%d fx %.1f fy %.1f cx %.1f cy %.1f", k.width, k.height,
                          k.fx, k.fy, k.cx, k.cy);
            if (k.valid()) depth_k_ = k;
          });
    }

    traj_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>("/control/trajectory", px4_qos);
    arm_pub_ = create_publisher<std_msgs::msg::Bool>("/command/arm", 10);
    offboard_pub_ = create_publisher<std_msgs::msg::Bool>("/command/offboard", 10);
    land_pub_ = create_publisher<std_msgs::msg::Empty>("/command/land", 10);
    vcmd_pub_ = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", px4_qos);
    state_pub_ = create_publisher<MissionState>("/mission/state", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/mission/path", rclcpp::QoS(1).transient_local());
    sensed_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("/mission/sensed_obstacles", 10);

    start_srv_ = create_service<std_srvs::srv::Trigger>(
        "/mission/start", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                                 std_srvs::srv::Trigger::Response::SharedPtr res) { on_start(res); });
    return_srv_ = create_service<std_srvs::srv::Trigger>(
        "/mission/return", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                                  std_srvs::srv::Trigger::Response::SharedPtr res) { on_return(res); });
    land_srv_ = create_service<std_srvs::srv::Trigger>(
        "/mission/land", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                                std_srvs::srv::Trigger::Response::SharedPtr res) { on_land(res); });
    hold_srv_ = create_service<std_srvs::srv::SetBool>(
        "/mission/hold", [this](const std_srvs::srv::SetBool::Request::SharedPtr req,
                                std_srvs::srv::SetBool::Response::SharedPtr res) { on_hold(req->data, res); });
    stick_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/mission/stick", 10, [this](geometry_msgs::msg::Twist::SharedPtr m) {
          // Body FLU in, stored as forward / right / up / clockwise yaw rate.
          const fm::Stick s{m->linear.x, -m->linear.y, m->linear.z, -m->angular.z};
          if (!std::isfinite(s.forward) || !std::isfinite(s.right) || !std::isfinite(s.up) ||
              !std::isfinite(s.yaw_rate))
            return;
          stick_ = s;
          stick_rx_ = steady_now();
        });
    manual_srv_ = create_service<ManualCommand>(
        "/mission/manual", [this](const ManualCommand::Request::SharedPtr req,
                                  ManualCommand::Response::SharedPtr res) { on_manual(*req, *res); });
    param_cb_ = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &ps) { return on_set_parameters(ps); });

    tick_timer_ = create_wall_timer(50ms, [this]() { tick(); });
    state_timer_ = create_wall_timer(100ms, [this]() { publish_state(); });
    gimbal_timer_ = create_wall_timer(100ms, [this]() { update_gimbal(); });
    sensed_timer_ = create_wall_timer(500ms, [this]() { publish_sensed(); });
    RCLCPP_INFO(get_logger(),
                "mission_manager ready: %zu buildings%s, grid %dx%dx%d @ %.1f m, target %s, depth %s (%s mount, "
                "%.0f m range, %.1f m/s below rooftops), home %s",
                city.buildings.size(), city_map_path.empty() ? " (no map: depth camera only)" : "", map_->nx(),
                map_->ny(), map_->nz(), mc.res, target_topic.c_str(), use_depth_ ? depth_topic.c_str() : "off",
                cam_mount_.on_gimbal ? "gimbal" : "body", depth_cfg_.max_range, canyon_speed_,
                home_from_px4_ ? "from PX4" : "from parameters");
  }

 private:
  // ---------------------------------------------------------------- commands
  /** Why a take-off is not possible now, or empty if it is. */
  std::string takeoff_refusal(bool need_target) const {
    if (state_ != MissionState::IDLE) return std::string("already flying (") + state_name(state_) + ")";
    if (!lpos_valid_) return "no valid local position from PX4";
    if (!landed_) return "vehicle is not landed";
    if (battery_ >= 0.0 && battery_ <= battery_return_) return "battery too low to start";
    if (need_target && !target_valid()) return "no target position";
    if (depth_blind()) return "no depth frames being mapped (camera, camera_info or PX4 time sync)";
    return "";
  }

  /** Arm and climb to `alt` over this spot; then follow the person, or hover (manual). */
  void begin_takeoff(double alt, bool manual, const std::string &why) {
    if (home_from_px4_ && !have_home_) {
      // PX4 publishes home only when it changes, so a stack started after
      // PX4 set it never hears it. PX4 resets home to where it arms, i.e.
      // here, and publishes that on arming.
      home_ = {veh_.x, veh_.y, 0.0};
      have_home_ = true;
      RCLCPP_INFO(get_logger(), "home: no home heard from PX4 yet, using the take-off point N %.1f E %.1f",
                  home_.x, home_.y);
    }
    takeoff_xy_ = veh_;
    takeoff_goal_alt_ = alt;
    manual_takeoff_ = manual;
    ref_.reset(veh_);
    yaw_sp_ = heading_;
    offboard_sent_ = false;
    clear_path();
    transition(MissionState::TAKEOFF, why);
  }

  void on_start(std_srvs::srv::Trigger::Response::SharedPtr res) {
    const std::string why = state_ == MissionState::IDLE ? takeoff_refusal(true)
                                                         : std::string("mission already running (") +
                                                               state_name(state_) + ")";
    res->success = why.empty();
    if (res->success) {
      begin_takeoff(takeoff_alt_, false, "start requested");
      res->message = "taking off";
    } else {
      res->message = why;
    }
    RCLCPP_INFO(get_logger(), "start: %s", res->message.c_str());
  }

  /** Into MANUAL (or stay there): stop following and hold the current pose until told otherwise. */
  void enter_manual(const std::string &why) {
    if (state_ != MissionState::MANUAL) {
      manual_goal_ = ref_.pos();
      manual_yaw_ = yaw_sp_;
      stick_flying_ = stick_was_active_ = false;
      transition(MissionState::MANUAL, why);
    } else {
      message_ = why;
    }
    manual_moving_ = false;
    paused_ = false;
    clear_path();
  }

  void on_manual(const ManualCommand::Request &req, ManualCommand::Response &res) {
    const double t = steady_now();
    char buf[160];
    res.success = false;
    const bool flying = airborne_state();
    const bool manual = state_ == MissionState::MANUAL;
    switch (req.command) {
      case ManualCommand::Request::TAKEOFF: {
        const double alt = req.value > 0.f ? double(req.value) : takeoff_alt_;
        const std::string why = takeoff_refusal(false);
        if (!why.empty()) {
          res.message = why;
        } else if (alt < manual_min_alt_ || alt > manual_max_alt_) {
          std::snprintf(buf, sizeof buf, "take-off height must be %.0f-%.0f m", manual_min_alt_, manual_max_alt_);
          res.message = buf;
        } else {
          std::snprintf(buf, sizeof buf, "taking off to %.0f m", alt);
          begin_takeoff(alt, true, std::string("operator: ") + buf);
          res.success = true;
          res.message = buf;
        }
        break;
      }
      case ManualCommand::Request::ALTITUDE:
      case ManualCommand::Request::CLIMB: {
        if (!flying) {
          res.message = std::string("not flying (") + state_name(state_) + ")";
          break;
        }
        const double now_alt = manual ? -manual_goal_.z : -veh_.z;
        const double alt = req.command == ManualCommand::Request::ALTITUDE ? double(req.value) : now_alt + req.value;
        const fm::Vec3 from = ref_.pos();
        const fm::Vec3 g{from.x, from.y, -alt};
        if (alt < manual_min_alt_ || alt > manual_max_alt_) {
          std::snprintf(buf, sizeof buf, "altitude must be %.0f-%.0f m (asked %.0f m)", manual_min_alt_,
                        manual_max_alt_, alt);
          res.message = buf;
        } else if (!map_->is_free(g, t) || !map_->segment_free(from, g, t, true, kEscape)) {
          res.message = "something is in the way at that height (a roof, an obstacle, or the map's ceiling)";
        } else {
          std::snprintf(buf, sizeof buf, "going to %.0f m", alt);
          enter_manual(std::string("operator: ") + buf);
          manual_goal_ = g;
          res.success = true;
          res.message = buf;
        }
        break;
      }
      case ManualCommand::Request::TURN: {
        if (!flying) {
          res.message = std::string("not flying (") + state_name(state_) + ")";
        } else if (std::abs(req.value) > 360.f) {
          res.message = "turn at most 360 degrees";
        } else {
          const double base = manual ? manual_yaw_ : yaw_sp_;
          const fm::Vec3 keep = manual && !manual_moving_ ? manual_goal_ : ref_.pos();
          std::snprintf(buf, sizeof buf, "turning %.0f degrees %s", std::abs(req.value),
                        req.value >= 0.f ? "right" : "left");
          enter_manual(std::string("operator: ") + buf);
          manual_goal_ = keep;
          manual_yaw_ = fm::wrap_pi(base + req.value * M_PI / 180.0);
          res.success = true;
          res.message = buf;
        }
        break;
      }
      case ManualCommand::Request::MOVE: {
        if (!flying) {
          res.message = std::string("not flying (") + state_name(state_) + ")";
          break;
        }
        const double dist = req.value;
        const double h = (manual ? manual_yaw_ : yaw_sp_) + req.direction_deg * M_PI / 180.0;
        const fm::Vec3 from = ref_.pos();
        const fm::Vec3 dest{from.x + dist * std::cos(h), from.y + dist * std::sin(h),
                            manual ? manual_goal_.z : from.z};
        if (dist < 0.5 || dist > manual_max_move_) {
          std::snprintf(buf, sizeof buf, "move 0.5-%.0f m at a time", manual_max_move_);
          res.message = buf;
        } else if (!map_->is_free(dest, t)) {
          res.message = "that spot is inside a building, an obstacle, or off the map";
        } else {
          const double yaw = manual ? manual_yaw_ : yaw_sp_;
          std::snprintf(buf, sizeof buf, "moving %.0f m", dist);
          enter_manual(std::string("operator: ") + buf);
          manual_goal_ = dest;
          manual_yaw_ = yaw;  // faces its way there, then back to this heading
          manual_moving_ = true;
          res.success = true;
          res.message = buf;
        }
        break;
      }
      case ManualCommand::Request::FOLLOW: {
        if (!manual) {
          res.message = flying ? "already following" : std::string("not flying (") + state_name(state_) + ")";
        } else if (!target_valid()) {
          res.message = "no target position";
        } else {
          clear_path();
          paused_ = false;
          transition(MissionState::TRANSIT, "operator: follow the person");
          res.success = true;
          res.message = "following the person";
        }
        break;
      }
      default:
        res.message = "unknown command " + std::to_string(req.command);
    }
    RCLCPP_INFO(get_logger(), "manual %u (%.1f, %.0f deg): %s", req.command, req.value, req.direction_deg,
                res.message.c_str());
  }

  void on_return(std_srvs::srv::Trigger::Response::SharedPtr res) {
    if (state_ == MissionState::IDLE || state_ == MissionState::LANDING) {
      res->success = false;
      res->message = std::string("nothing to return from (") + state_name(state_) + ")";
    } else {
      clear_path();
      paused_ = false;
      return_phase_ = ReturnPhase::kToCheckPoint;
      transition(MissionState::RETURN, "return requested");
      res->success = true;
      res->message = "returning home";
    }
    RCLCPP_INFO(get_logger(), "return: %s", res->message.c_str());
  }

  void on_land(std_srvs::srv::Trigger::Response::SharedPtr res) {
    if (state_ == MissionState::IDLE || state_ == MissionState::LANDING) {
      res->success = false;
      res->message = std::string("not flying (") + state_name(state_) + ")";
    } else {
      land_pub_->publish(std_msgs::msg::Empty());
      clear_path();
      paused_ = false;
      transition(MissionState::LANDING, "operator: land here");
      res->success = true;
      res->message = "landing where it is";
    }
    RCLCPP_INFO(get_logger(), "land: %s", res->message.c_str());
  }

  void on_hold(bool hold, std_srvs::srv::SetBool::Response::SharedPtr res) {
    if (hold && !airborne_state()) {
      res->success = false;
      res->message = std::string("nothing to hold (") + state_name(state_) + ")";
    } else if (hold) {
      if (!paused_) {
        paused_ = true;
        paused_at_ = now();
        hold_point_ = ref_.pos();
        clear_path();
        message_ = "operator: holding position";
        RCLCPP_INFO(get_logger(), "hold: holding at (%.1f, %.1f, alt %.1f)", hold_point_.x, hold_point_.y,
                    -hold_point_.z);
      }
      res->success = true;
      res->message = "holding position";
    } else if (!paused_) {
      res->success = false;
      res->message = "not holding";
    } else {
      // The state's timers (lost, acquire) do not run while held.
      state_since_ = state_since_ + (now() - paused_at_);
      paused_ = false;
      message_ = "operator: resumed";
      RCLCPP_INFO(get_logger(), "hold: resumed %s", state_name(state_));
      res->success = true;
      res->message = std::string("resumed ") + state_name(state_);
    }
  }

  rcl_interfaces::msg::SetParametersResult on_set_parameters(const std::vector<rclcpp::Parameter> &ps) {
    rcl_interfaces::msg::SetParametersResult r;
    r.successful = true;
    // Check them all first: a refused batch changes nothing.
    for (const auto &p : ps) {
      const double *lim = p.get_name() == "follow_distance_m" ? kFollowDist
                          : p.get_name() == "follow_alt_m"    ? kFollowAlt
                                                              : nullptr;
      if (!lim) continue;
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
        r.successful = false;
        r.reason = p.get_name() + " must be a number with a decimal point";
      } else if (p.as_double() < lim[0] || p.as_double() > lim[1]) {
        r.successful = false;
        r.reason = p.get_name() + " must be " + std::to_string(int(lim[0])) + "-" + std::to_string(int(lim[1])) + " m";
      }
    }
    if (!r.successful) return r;
    for (const auto &p : ps) {
      if (p.get_name() == "follow_distance_m") follow_dist_ = p.as_double();
      if (p.get_name() == "follow_alt_m") follow_alt_ = p.as_double();
      if (p.get_name() == "follow_distance_m" || p.get_name() == "follow_alt_m")
        RCLCPP_INFO(get_logger(), "%s set to %.1f m", p.get_name().c_str(), p.as_double());
    }
    return r;
  }

  // ------------------------------------------------------------------- tick
  void tick() {
    const double t = steady_now();
    const bool tgt_ok = target_valid();
    const bool visual = tgt_ok && target_visual_;
    no_visual_for_ = visual ? 0.0 : no_visual_for_ + kDt;
    update_target_motion(tgt_ok, visual);
    collect_plan();
    apply_hits();

    if (airborne_state() && offboard_seen_ && nav_state_ != VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
      // Pilot/failsafe took over: never fight it.
      transition(MissionState::IDLE, "PX4 left offboard (nav_state " + std::to_string(nav_state_) +
                                         ") - mission aborted");
      return;
    }

    if (airborne_state() && state_ != MissionState::RETURN && battery_low()) {
      clear_path();
      paused_ = false;
      return_phase_ = ReturnPhase::kToCheckPoint;
      transition(MissionState::RETURN, "battery low (" + std::to_string(int(battery_ * 100)) + " %), returning home");
    }

    // Sticks touched in flight: the operator takes over, as on a commercial drone.
    const bool stick = t - stick_rx_ < stick_timeout_ && stick_.active();
    if (stick && airborne_state()) {
      if (battery_low()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "battery low: ignoring the keys, returning home");
      } else if (state_ != MissionState::MANUAL || paused_) {
        enter_manual("operator: flying with keys");
      }
    }

    fm::Vec3 goal = ref_.pos();
    fm::Vec3 goal_vel{};
    double yaw_goal = yaw_sp_;
    bool face_travel = false;
    ref_.set_v_max(max_speed_);

    if (paused_) {
      // Operator hold: stay put, keep facing the target; the state machine waits.
      goal = hold_point_;
      yaw_goal = tgt_ok ? fm::bearing(veh_, target_) : yaw_sp_;
    } else
    switch (state_) {
      case MissionState::IDLE:
        return;  // no setpoints: control_node stays idle

      case MissionState::TAKEOFF: {
        goal = {takeoff_xy_.x, takeoff_xy_.y, -takeoff_goal_alt_};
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
        if (armed_ && -veh_.z > takeoff_goal_alt_ - 0.5) {
          if (manual_takeoff_) {
            manual_goal_ = goal;
            manual_yaw_ = yaw_sp_;
            manual_moving_ = false;
            transition(MissionState::MANUAL, "take-off complete, hovering");
          } else {
            transition(MissionState::TRANSIT, "takeoff complete");
          }
        }
        break;
      }

      case MissionState::MANUAL: {
        if (stick || stick_flying_) {
          fly_stick(stick, t, goal, goal_vel);
          yaw_goal = manual_yaw_;
          break;
        }
        if (manual_moving_) {
          navigate(manual_goal_, {}, t, goal, goal_vel);
          face_travel = true;
          if ((veh_ - manual_goal_).norm() < 1.0) manual_moving_ = false;
        } else {
          goal = manual_goal_;  // straight up/down or hover: checked free when commanded
        }
        yaw_goal = manual_yaw_;
        break;
      }

      case MissionState::TRANSIT: {
        if (!tgt_ok) {
          enter_lost();
          break;
        }
        const fm::Vec3 dest = standoff(fm::bearing(target_, veh_), t);
        navigate(dest, target_vel_, t, goal, goal_vel);
        face_travel = true;
        if ((veh_ - dest).norm() < 3.0) {
          if (visual) {
            transition(MissionState::FOLLOW, "at follow distance, camera locked");
          } else {
            transition(MissionState::ACQUIRE, "at GPS position, looking for the target");
          }
        }
        break;
      }

      case MissionState::ACQUIRE: {
        if (visual) {
          transition(MissionState::FOLLOW, "camera locked on target");
          break;
        }
        if (!tgt_ok) {
          enter_lost();
          break;
        }
        // Hold the standoff around the GPS fix, camera on it, until a lock.
        navigate(standoff(leash_bearing(), t), {}, t, goal, goal_vel);
        yaw_goal = fm::bearing(veh_, target_);
        if (since_transition() > lost_timeout_) start_search("no camera lock at the GPS position");
        break;
      }

      case MissionState::FOLLOW: {
        if (!tgt_ok || no_visual_for_ > visual_grace_) {
          enter_lost();
          break;
        }
        const fm::Vec3 dest = standoff(leash_bearing(), t);
        navigate(dest, target_vel_, t, goal, goal_vel);
        yaw_goal = fm::bearing(veh_, target_);
        // Orbit only once on the ring; otherwise keep closing in.
        if (stopped_for_ > stop_time_ && std::abs((veh_ - target_).norm_xy() - follow_dist_) < 1.5) {
          orbit_angle_ = fm::bearing(target_, veh_);
          orbit_dir_ = 1.0;
          clear_path();
          transition(MissionState::ORBIT, "target stopped");
        }
        break;
      }

      case MissionState::ORBIT: {
        if (!tgt_ok || no_visual_for_ > visual_grace_) {
          enter_lost();
          break;
        }
        if (target_speed_ > resume_speed_) {
          transition(MissionState::FOLLOW, "target moving");
          break;
        }
        if (std::abs((veh_ - target_).norm_xy() - follow_dist_) > 2.5) {
          transition(MissionState::FOLLOW, "off the orbit ring - re-approaching");
          break;
        }
        goal = orbit_step(t, goal_vel);
        yaw_goal = fm::bearing(veh_, target_);
        break;
      }

      case MissionState::LOST: {
        if (visual) {
          transition(MissionState::FOLLOW, "target reacquired");
          break;
        }
        if (tgt_ok) {  // no camera lock, but GPS still says where they went
          navigate(standoff(leash_bearing(), t), {}, t, goal, goal_vel);
        } else {
          goal = lost_hold_;
        }
        yaw_goal = fm::bearing(veh_, target_);
        if (since_transition() > lost_timeout_)
          start_search("target lost " + std::to_string(int(lost_timeout_)) + " s");
        break;
      }

      case MissionState::SEARCH: {
        if (visual) {
          clear_path();
          transition(MissionState::TRANSIT, "target found");
          break;
        }
        if (tgt_ok) search_center_ = target_;  // keep centring on the latest GPS fix
        ref_.set_v_max(search_speed_);
        yaw_goal = fm::bearing(veh_, search_center_);
        if (search_phase_ == 0) {
          // Straight up is safe: the current position is outside every
          // inflated footprint, and buildings are prisms.
          goal = {veh_.x, veh_.y, -search_alt_};
          if (-veh_.z > search_alt_ - 1.0) search_phase_ = 1;
        } else {  // expanding spiral above all buildings, holding the outer ring
          const double r = search_r0_ + search_spacing_ * search_angle_ / (2 * M_PI);
          search_angle_ = r < search_max_r_
                              ? fm::spiral_step(search_angle_, search_r0_, search_spacing_, search_speed_, kDt)
                              : search_angle_ + search_speed_ * kDt / search_max_r_;
          goal = fm::orbit_point(search_center_, std::min(r, search_max_r_), search_angle_, 0.0);
          goal.z = -search_alt_;
        }
        break;
      }

      case MissionState::RETURN: {
        const fm::Vec3 over_pad{home_.x, home_.y, -takeoff_alt_};
        if (return_phase_ == ReturnPhase::kToCheckPoint) {
          // Stop short of the pad, on the side we arrive from, to look at it.
          const fm::Vec3 check = pad_check_point(t);
          navigate(check, {}, t, goal, goal_vel);
          face_travel = true;
          if ((veh_ - check).norm() < 1.5) {
            return_phase_ = ReturnPhase::kCheckingPad;
            pad_clear_for_ = 0.0;
            clear_path();
            RCLCPP_INFO(get_logger(), "at pad check point, looking at the pad");
          }
        } else if (return_phase_ == ReturnPhase::kCheckingPad) {
          goal = ref_.pos();
          yaw_goal = fm::bearing(veh_, home_);
          pad_clear_for_ = pad_occupied() ? 0.0 : pad_clear_for_ + kDt;
          if (pad_occupied())
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "someone is on the pad: holding");
          if (pad_clear_for_ > pad_clear_time_ &&
              std::abs(fm::wrap_pi(heading_ - fm::bearing(veh_, home_))) < kMaxTravelYawErr) {
            return_phase_ = ReturnPhase::kToPad;
            RCLCPP_INFO(get_logger(), "pad clear");
          }
        } else {
          navigate(over_pad, {}, t, goal, goal_vel);
          yaw_goal = fm::bearing(veh_, home_);
          if ((veh_ - over_pad).norm_xy() < 0.5 && std::abs(veh_.z - over_pad.z) < 0.5 && ref_.vel().norm() < 0.5) {
            land_pub_->publish(std_msgs::msg::Empty());
            clear_path();
            transition(MissionState::LANDING, "over pad, landing");
          }
        }
        break;
      }

      case MissionState::LANDING:
        if (landed_ && !armed_) transition(MissionState::IDLE, "landed and disarmed");
        return;  // PX4 auto-land owns the vehicle
    }

    if (face_travel) {
      // Look where we fly so the forward depth camera sees what is ahead,
      // and don't set off until it does.
      const fm::Vec3 d = goal - ref_.pos();
      if (d.norm_xy() > 1.0) {
        yaw_goal = std::atan2(d.y, d.x);
        if (std::abs(fm::wrap_pi(heading_ - yaw_goal)) > kMaxTravelYawErr) {
          goal = ref_.pos();
          goal_vel = {};
        }
      } else {
        yaw_goal = state_ == MissionState::MANUAL ? manual_yaw_ : fm::bearing(veh_, target_);
      }
    }
    // Closed loop on the depth camera: below rooftops (everywhere without a
    // map) obstacles are only known from it, so without fresh depth hold
    // position instead of flying on what the map last held.
    if (airborne_state() && -veh_.z < rooftop_alt_ && depth_blind()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "depth camera blind for %.1f s: holding",
                           steady_now() - last_depth_ok_);
      goal = ref_.pos();
      goal_vel = {};
    }
    if (nav_state_ == VehicleStatus::NAVIGATION_STATE_OFFBOARD) offboard_seen_ = true;
    ref_.step(goal, goal_vel, veh_, kDt);
    yaw_sp_ = fm::step_yaw(yaw_sp_, yaw_goal, yaw_rate_, kDt);
    publish_setpoint();
  }

  // ---------------------------------------------------------- stick flying
  /**
   * Keys held: fly the stick velocity (the reference ramps to it at
   * max_accel_). Let go: zero velocity at the reference itself, so it brakes
   * at max_accel_ without springing back, then holds where it stopped; PX4
   * levels the drone once it is no longer accelerating.
   */
  void fly_stick(bool active, double t, fm::Vec3 &goal, fm::Vec3 &goal_vel) {
    if (!active && stick_was_active_) {
      // Let go: brake from where the drone really is and how fast it really
      // goes. The reference leads the drone while it speeds up; braking from
      // there would stop short of the drone, which then springs back.
      ref_.reset(veh_, veh_vel_);
    }
    stick_was_active_ = active;
    const fm::Vec3 from = ref_.pos();
    goal = from;
    manual_goal_ = from;
    if (!active) {
      goal_vel = {};
      manual_yaw_ = yaw_sp_;
      if (ref_.vel().norm() < 0.05) stick_flying_ = false;  // stopped: MANUAL holds manual_goal_
      return;
    }
    if (manual_moving_) {  // keys override a voice move in progress
      manual_moving_ = false;
      clear_path();
    }
    stick_flying_ = true;
    const double cap = -from.z < rooftop_alt_ ? std::min(max_speed_, canyon_speed_) : max_speed_;
    fm::Vec3 v = fm::stick_velocity(stick_, yaw_sp_, cap, std::min(cap, stick_blind_speed_));

    // Brake for anything within stopping distance (plus a margin) along the way.
    const char *note = nullptr;
    const double vh = v.norm_xy();
    if (vh > 0.05) {
      const double look = vh * vh / (2.0 * max_accel_) + kStickMargin;
      const fm::Vec3 probe{from.x + v.x / vh * look, from.y + v.y / vh * look, from.z};
      if (!map_->segment_free(from, probe, t, true, kEscape)) {
        v.x = v.y = 0.0;
        note = "obstacle ahead: braking";
      }
    }
    if (std::abs(v.z) > 0.05) {
      const bool climbing = v.z < 0.0;  // NED
      const double stop = v.z * v.z / (2.0 * max_accel_);
      const double alt_after = -from.z + (climbing ? stop : -stop);
      const fm::Vec3 probe{from.x, from.y, from.z + (climbing ? -1.0 : 1.0) * (stop + kStickMargin)};
      if (climbing ? alt_after > manual_max_alt_ : alt_after < manual_min_alt_) {
        v.z = 0.0;
        note = climbing ? "at the height limit" : "at the lowest height";
      } else if (!map_->segment_free(from, probe, t, true, kEscape)) {
        v.z = 0.0;
        note = climbing ? "something above: stopped climbing" : "something below: stopped descending";
      }
    }
    goal_vel = v;
    manual_yaw_ = fm::wrap_pi(yaw_sp_ + std::clamp(stick_.yaw_rate, -yaw_rate_, yaw_rate_) * kDt);
    if (note) {
      if (message_ != note) RCLCPP_INFO(get_logger(), "keys: %s", note);
      message_ = note;
    } else {
      message_ = "operator: flying with keys";
    }
  }

  bool battery_low() const { return battery_ >= 0.0 && battery_ <= battery_return_; }

  // ----------------------------------------------------------- navigation
  /**
   * Fly to `dest`: direct when the straight line from the reference is free,
   * otherwise along a planned path. Writes the reference goal/feed-forward.
   */
  void navigate(const fm::Vec3 &dest, const fm::Vec3 &dest_vel, double t, fm::Vec3 &goal,
                fm::Vec3 &goal_vel) {
    const fm::Vec3 from = ref_.pos();
    const double v_cap = -from.z < rooftop_alt_ ? std::min(max_speed_, canyon_speed_) : max_speed_;
    ref_.set_v_max(v_cap);
    // Direct flight only from free space: getting out of a margin or a fresh
    // detection goes through the planner, which leaves by the nearest edge.
    if (map_->segment_free(from, dest, t)) {
      if (!follower_.empty()) clear_path();
      goal = dest;
      goal_vel = dest_vel;
      return;
    }
    const bool stale = follower_.empty() || (plan_goal_ - dest).norm() > 4.0 ||
                       t - plan_time_ > replan_period_ ||
                       !follower_.ahead_free(from, 20.0, *map_, t, kEscape);
    if (stale) request_plan(from, dest, t);

    // Stopping distance at the current speed plus 2 m.
    const double v = ref_.vel().norm();
    const double brake = v * v / (2.0 * max_accel_) + 2.0;
    if (follower_.empty() || !follower_.ahead_free(from, brake, *map_, t, kEscape)) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "holding at (%.1f, %.1f, alt %.1f): %s",
                           from.x, from.y, -from.z,
                           follower_.empty() ? "waiting for a path" : "path blocked within braking distance");
      goal = from;  // hold until a usable path arrives
      goal_vel = {};
      return;
    }
    follower_.carrot(from, lookahead_, v_cap, max_accel_, goal, goal_vel, corner_tol_);
    // Otherwise the pull toward the carrot adds speed back on top of the corner limit.
    ref_.set_v_max(std::min(v_cap, std::max(goal_vel.norm(), kMinPathSpeed)));
  }

  void request_plan(const fm::Vec3 &from, const fm::Vec3 &dest, double t) {
    if (plan_future_.valid()) return;  // one at a time
    pending_goal_ = dest;
    pending_gen_ = plan_gen_;
    plan_time_ = t;
    plan_future_ = std::async(std::launch::async, [this, from, dest, t]() { return planner_->plan(from, dest, t); });
  }

  void collect_plan() {
    if (!plan_future_.valid() || plan_future_.wait_for(0s) != std::future_status::ready) return;
    const fm::PlanResult r = plan_future_.get();
    if (pending_gen_ != plan_gen_) return;  // requested before a state change
    if (!r.ok) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "no path to (%.1f, %.1f, alt %.1f) after %zu expansions",
                           pending_goal_.x, pending_goal_.y, -pending_goal_.z, r.expansions);
      return;
    }
    follower_.set(r.path);
    plan_goal_ = pending_goal_;
    publish_path(r.path);
    RCLCPP_INFO(get_logger(), "planned %zu legs, %.1f s flight (%zu expansions)", r.path.size() - 1, r.time_s,
                r.expansions);
  }

  void clear_path() {
    ++plan_gen_;
    follower_.set({});
    publish_path({});
  }

  /** Where to stop and look at the pad: on the approach side, clear of obstacles. */
  fm::Vec3 pad_check_point(double t) {
    const fm::Vec3 pad{home_.x, home_.y, 0.0};
    fm::Vec3 p;
    fm::safe_standoff(*map_, pad, pad_check_dist_, takeoff_alt_, fm::bearing(pad, veh_), t, p);
    return p;
  }

  /** Someone within the clear radius of the pad. Without perception nobody can be seen. */
  bool pad_occupied() const {
    return pad_occupied_ && (now() - tracks_rx_).seconds() < 1.0;
  }

  /** Map-aware follow point, preferring `bearing` (target -> drone). */
  fm::Vec3 standoff(double bearing, double t) {
    fm::Vec3 p;
    if (!fm::safe_standoff(*map_, target_, follow_dist_, follow_alt_, bearing, t, p))
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "no clear standoff around target; holding overhead");
    return p;
  }

  /** Orbit one tick; reverse at obstacles or blocked sight lines, hold if boxed in. */
  fm::Vec3 orbit_step(double t, fm::Vec3 &goal_vel) {
    const fm::Vec3 eye{target_.x, target_.y, target_.z - fm::kTargetEyeHeight};
    const double w = orbit_speed_ / follow_dist_;
    for (int attempt = 0; attempt < 2; ++attempt) {
      const double a = fm::wrap_pi(orbit_angle_ + orbit_dir_ * w * kDt);
      const fm::Vec3 p = fm::orbit_point(target_, follow_dist_, a, follow_alt_);
      if (map_->is_free(p, t) && map_->segment_free(ref_.pos(), p, t) && map_->line_of_sight(p, eye)) {
        orbit_angle_ = a;
        goal_vel = fm::Vec3{-std::sin(a), std::cos(a), 0.0} * (orbit_dir_ * orbit_speed_);
        return p;
      }
      orbit_dir_ = -orbit_dir_;
    }
    goal_vel = {};
    return ref_.pos();
  }

  // ------------------------------------------------------------ depth camera
  /**
   * One depth frame into the map. The camera is placed where it was when the
   * frame was taken: vehicle position, vehicle attitude and (on a gimbal) the
   * gimbal attitude, interpolated to the frame's stamp on the ROS clock.
   * Frames that cannot be placed are dropped, loudly: mapping with a wrong
   * pose would put obstacles in the wrong place.
   */
  void on_depth(const sensor_msgs::msg::Image &m) {
    const double arrival = now().seconds();
    const double t = stamp_mapper_.to_ros(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, arrival);
    if (++depth_frames_ % 2) return;  // halve the rate: 15 Hz -> 7.5 Hz
    if (!have_att_ || !lpos_valid_) return;
    if (!depth_k_.valid()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "depth frames but no camera_info yet: not mapping");
      return;
    }
    if (int(m.width) != depth_k_.width || int(m.height) != depth_k_.height) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "depth image %ux%u does not match its camera_info %dx%d: not mapping (align depth "
                           "to the camera it is described by)",
                           m.width, m.height, depth_k_.width, depth_k_.height);
      return;
    }
    std::string err;
    if (!fm::decode_depth(m.data.data(), m.data.size(), m.step, int(m.width), int(m.height), m.encoding,
                          m.is_bigendian, depth_scale_16u_, depth_buf_, err)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "depth image: %s: not mapping", err.c_str());
      return;
    }
    if (pos_buf_.empty() || att_buf_.empty() || (cam_mount_.on_gimbal && gimbal_buf_.empty())) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no %s attitude from PX4: not mapping depth",
                           gimbal_buf_.empty() ? "gimbal" : "vehicle");
      return;
    }
    // Stale pose data means the camera's pose at this frame is unknown.
    const double newest = std::min({pos_buf_.newest_time(), att_buf_.newest_time(),
                                    cam_mount_.on_gimbal ? gimbal_buf_.newest_time() : t});
    if (t - newest > kMaxPoseAge) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "depth frame %.2f s newer than the latest pose: not mapping (check PX4 time sync)",
                           t - newest);
      return;
    }
    last_depth_ok_ = steady_now();  // the frame can be placed: the camera is working
    if (state_ == MissionState::IDLE) return;  // on the ground: nothing to map
    const auto nlerp = [](const fm::Quat &a, const fm::Quat &b, double s) { return fm::quat_nlerp(a, b, s); };
    const fm::Quat qv = att_buf_.at(t, nlerp);
    const fm::Quat qg = cam_mount_.on_gimbal ? gimbal_buf_.at(t, nlerp) : qv;
    const fm::CameraPose cam = fm::camera_pose(cam_mount_, pos_buf_.at(t, fm::lerp_vec), qv, qg);
    const auto pts = fm::depth_points(*map_, depth_buf_.data(), depth_k_, cam, depth_cfg_);
    pending_hits_.insert(pending_hits_.end(), pts.begin(), pts.end());
    apply_hits();
  }

  /** Write buffered depth hits unless the planner thread is reading the map. */
  void apply_hits() {
    if (plan_future_.valid() || pending_hits_.empty()) return;
    const double expiry = steady_now() + depth_cfg_.lifetime;
    for (const auto &p : pending_hits_) {
      map_->add_dynamic(p, depth_cfg_.inflate, expiry);
      const fm::GridIndex g = map_->index(p);
      sensed_[(uint64_t(uint32_t(g.i)) << 32) | uint32_t(g.j)] = {p, expiry};
    }
    pending_hits_.clear();
  }

  /** What the depth camera has put in the map and has not yet expired. */
  void publish_sensed() {
    const double t = steady_now();
    geometry_msgs::msg::PoseArray msg;
    msg.header.stamp = now();
    msg.header.frame_id = "ned_home";
    for (auto it = sensed_.begin(); it != sensed_.end();) {
      if (it->second.expiry <= t) {
        it = sensed_.erase(it);
        continue;
      }
      geometry_msgs::msg::Pose pose;
      pose.position.x = it->second.point.x;
      pose.position.y = it->second.point.y;
      pose.position.z = it->second.point.z;
      pose.orientation.w = 1.0;
      msg.poses.push_back(pose);
      ++it;
    }
    sensed_pub_->publish(msg);
  }

  // --------------------------------------------------------------- helpers
  bool target_valid() const { return have_target_ && (now() - target_rx_).seconds() < target_timeout_; }

  void update_target_motion(bool tgt_ok, bool visual) {
    if (!tgt_ok) return;
    target_speed_ = 0.8 * target_speed_ + 0.2 * target_vel_.norm_xy();
    // Speed from 1 Hz GPS is too noisy to decide the target has stopped.
    stopped_for_ = visual && target_speed_ < stop_speed_ ? stopped_for_ + kDt : 0.0;
  }

  void start_search(const std::string &why) {
    search_center_ = target_;
    search_angle_ = 0.0;
    search_phase_ = 0;
    clear_path();
    transition(MissionState::SEARCH, why);
  }

  /** Current target -> drone bearing; behind the target when overhead. */
  double leash_bearing() const {
    const fm::Vec3 d = veh_ - target_;
    if (d.norm_xy() > 0.5) return std::atan2(d.y, d.x);
    return target_vel_.norm_xy() > stop_speed_ ? std::atan2(-target_vel_.y, -target_vel_.x) : heading_ + M_PI;
  }

  void enter_lost() {
    lost_hold_ = ref_.pos();
    clear_path();
    transition(MissionState::LOST, target_valid() ? "camera lost the target" : "target position stale");
  }

  /** No depth frame placed recently (always false with use_depth_camera off). */
  bool depth_blind() const { return use_depth_ && steady_now() - last_depth_ok_ > depth_timeout_; }

  static bool airborne_state_value(uint8_t s) {
    return s != MissionState::IDLE && s != MissionState::LANDING && s != MissionState::TAKEOFF;
  }
  bool airborne_state() const { return airborne_state_value(state_); }

  double since_transition() const { return (now() - state_since_).seconds(); }

  void transition(uint8_t s, const std::string &why) {
    RCLCPP_INFO(get_logger(), "%s -> %s: %s", state_name(state_), state_name(s), why.c_str());
    if (s == MissionState::IDLE) offboard_seen_ = false;
    if (!airborne_state_value(s)) paused_ = false;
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

  void publish_path(const std::vector<fm::Vec3> &path) {
    nav_msgs::msg::Path msg;
    msg.header.stamp = now();
    msg.header.frame_id = "ned_home";
    for (const auto &p : path) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = msg.header;
      ps.pose.position.x = p.x;
      ps.pose.position.y = p.y;
      ps.pose.position.z = p.z;
      ps.pose.orientation.w = 1.0;
      msg.poses.push_back(ps);
    }
    path_pub_->publish(msg);
  }

  void send_vehicle_command(uint16_t cmd, float p1, float p2, float p3 = NAN, float p4 = NAN, float p5 = 0.f,
                            float p7 = 0.f) {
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
    if (state_ == MissionState::RETURN && return_phase_ != ReturnPhase::kToCheckPoint) {
      pitch = fm::gimbal_to(veh_, heading_, home_, gimbal_yaw_limit_).pitch_deg;  // watch the pad
    } else
    if (state_ == MissionState::FOLLOW || state_ == MissionState::ORBIT || state_ == MissionState::LOST ||
        state_ == MissionState::ACQUIRE || (state_ == MissionState::TRANSIT && (target_ - veh_).norm_xy() < 30.0)) {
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
    m.target_visual = target_valid() && target_visual_;
    m.target_age_s = have_target_ ? float((now() - target_rx_).seconds()) : -1.f;
    m.target_distance_m = have_target_ ? float((target_ - veh_).norm_xy()) : -1.f;
    m.target_speed_mps = float(target_speed_);
    m.target_position = {float(target_.x), float(target_.y), float(target_.z)};
    const auto &p = ref_.pos();
    m.setpoint_position = {float(p.x), float(p.y), float(p.z)};
    m.setpoint_yaw = float(yaw_sp_);
    m.path_points = uint16_t(follower_.path().size());
    m.path_remaining_m = float(follower_.remaining(ref_.pos()));
    m.paused = paused_;
    m.follow_distance_m = float(follow_dist_);
    m.follow_alt_m = float(follow_alt_);
    m.depth_ok = !depth_blind();
    m.home_position = {float(home_.x), float(home_.y)};
    m.message = message_;
    state_pub_->publish(m);
  }

  // ----------------------------------------------------------------- state
  fm::Reference ref_;
  double max_speed_, max_accel_, takeoff_alt_, follow_dist_, follow_alt_, orbit_speed_;
  double stop_speed_, resume_speed_, stop_time_, target_timeout_, lost_timeout_;
  double search_r0_, search_spacing_, search_max_r_, search_speed_, search_alt_;
  double yaw_rate_, gimbal_yaw_limit_, lookahead_, corner_tol_, replan_period_, canyon_speed_, rooftop_alt_{0};
  fm::Vec3 home_;

  std::unique_ptr<fm::OccupancyMap> map_;
  std::unique_ptr<fm::TimeAStar> planner_;
  fm::PathFollower follower_;
  std::future<fm::PlanResult> plan_future_;
  fm::Vec3 pending_goal_{}, plan_goal_{};
  double plan_time_{-1e9};
  unsigned plan_gen_{0}, pending_gen_{0};
  fm::DepthMapperConfig depth_cfg_;
  fm::CameraMount cam_mount_;
  fm::Intrinsics depth_k_;  // from camera_info; invalid until the first one
  double depth_scale_16u_{0.001};
  std::vector<float> depth_buf_;
  fm::StampMapper stamp_mapper_;  // depth frames
  fm::StampMapper pos_clock_{1.0, kPx4SameClock}, att_clock_{1.0, kPx4SameClock}, gimbal_clock_{1.0, kPx4SameClock};
  bool use_depth_{true};
  double depth_timeout_{1.0};
  double last_depth_ok_{-1e9};  // steady clock
  fm::TimedBuffer<fm::Vec3> pos_buf_;
  fm::TimedBuffer<fm::Quat> att_buf_;
  fm::TimedBuffer<fm::Quat> gimbal_buf_;
  unsigned depth_frames_{0};
  bool home_from_px4_{true}, have_home_{false};
  std::vector<fm::Vec3> pending_hits_;
  struct SensedPoint {
    fm::Vec3 point;
    double expiry;
  };
  std::unordered_map<uint64_t, SensedPoint> sensed_;  // one per grid column

  fm::Vec3 veh_{}, veh_vel_{};
  double heading_{0};
  std::array<float, 4> q_{1, 0, 0, 0};
  bool lpos_valid_{false}, have_att_{false}, armed_{false}, landed_{true};
  uint8_t nav_state_{0};

  fm::Vec3 target_{}, target_vel_{};
  rclcpp::Time target_rx_{0, 0, RCL_ROS_TIME};
  bool have_target_{false}, target_visual_{false};
  double target_speed_{0}, stopped_for_{0}, no_visual_for_{0}, visual_grace_{1.0};

  uint8_t state_{MissionState::IDLE};
  rclcpp::Time state_since_{0, 0, RCL_ROS_TIME};
  std::string message_{"waiting for start"};
  bool offboard_sent_{false}, offboard_seen_{false};
  int search_phase_{0};
  fm::Vec3 takeoff_xy_{}, lost_hold_{}, search_center_{};
  double yaw_sp_{0}, orbit_angle_{0}, orbit_dir_{1}, search_angle_{0};
  unsigned gimbal_ticks_{0};
  bool paused_{false};
  // MANUAL: where to be and which way to face; moving = flying a MOVE via the planner
  fm::Vec3 manual_goal_{};
  double manual_yaw_{0}, takeoff_goal_alt_{5.0};
  bool manual_moving_{false}, manual_takeoff_{false};
  // Stick (keyboard) input and whether it is flying or still braking
  fm::Stick stick_{};
  double stick_rx_{-1e9}, stick_timeout_{0.3}, stick_blind_speed_{3.0};
  bool stick_flying_{false}, stick_was_active_{false};
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr stick_sub_;
  double manual_min_alt_{2.0}, manual_max_alt_{50.0}, manual_max_move_{50.0};
  rclcpp::Service<ManualCommand>::SharedPtr manual_srv_;
  rclcpp::Time paused_at_{0, 0, RCL_ROS_TIME};
  fm::Vec3 hold_point_{};

  enum class ReturnPhase { kToCheckPoint, kCheckingPad, kToPad };
  ReturnPhase return_phase_{ReturnPhase::kToCheckPoint};
  double battery_{-1.0}, battery_return_, pad_check_dist_, pad_clear_radius_, pad_clear_time_, pad_clear_for_{0};
  bool pad_occupied_{false};
  rclcpp::Time tracks_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<px4_msgs::msg::BatteryStatus>::SharedPtr battery_sub_;
  rclcpp::Subscription<follow_msgs::msg::TrackArray>::SharedPtr tracks_sub_;

  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr lpos_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr att_sub_;
  rclcpp::Subscription<VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_sub_;
  rclcpp::Subscription<TargetState>::SharedPtr target_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_sub_;
  rclcpp::Subscription<px4_msgs::msg::GimbalDeviceAttitudeStatus>::SharedPtr gimbal_sub_;
  rclcpp::Subscription<px4_msgs::msg::HomePosition>::SharedPtr home_sub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr traj_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr arm_pub_, offboard_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr land_pub_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr vcmd_pub_;
  rclcpp::Publisher<MissionState>::SharedPtr state_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr sensed_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_, return_srv_, land_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr hold_srv_;
  OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::TimerBase::SharedPtr tick_timer_, state_timer_, gimbal_timer_, sensed_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionManager>());
  rclcpp::shutdown();
  return 0;
}
