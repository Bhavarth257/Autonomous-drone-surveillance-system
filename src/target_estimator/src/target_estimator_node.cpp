/**
 * @file target_estimator_node.cpp
 * @brief Converts HAWKEYE image-space target state to 3D NED
 *
 * Receives TargetState from hawkeye_node (image-space encoding):
 *   position[0] = x_px (pixel centre x)
 *   position[1] = y_px (pixel centre y)
 *   position[2] = w_px (bounding-box width, pixels)
 *   velocity[0] = vx_px/s (image-space velocity x)
 *   velocity[1] = vy_px/s (image-space velocity y)
 *
 * 3D reconstruction pipeline:
 *   1. Depth:        z_est = f_x * S_prior / w_bbox  (clamped [5 m, 2000 m])
 *   2. Back-project: X_c = (x_px - c_x) * z_est / f_x
 *                    Y_c = (y_px - c_y) * z_est / f_y
 *   3. Rotate:       p_NED = R_cam2ned · [X_c, Y_c, z_est]ᵀ
 *   4. Velocity:     finite-diff + single-pole IIR (cutoff 20 Hz)
 *
 * Publishes: TargetState on /target/estimated_state (same format as
 *            ground truth, consumed by mission_manager)
 *
 * PARAMETERS:
 *   f_x               focal length x (px)          [763.0]
 *   f_y               focal length y (px)          [763.0]
 *   cx                principal point x            [640.0]
 *   cy                principal point y            [360.0]
 *   target_wingspan_m physical wingspan (m)        [0.65]
 *   depth_min_m       depth clamp minimum          [5.0]
 *   depth_max_m       depth clamp maximum          [2000.0]
 *   vel_lpf_cutoff_hz velocity IIR cutoff          [20.0]
 *   camera_pitch_deg  camera pitch wrt body FRD    [0.0]
 */

#include <rclcpp/rclcpp.hpp>
#include <follow_msgs/msg/target_state.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>

#include <Eigen/Dense>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>

using namespace std::chrono_literals;
using TargetState = follow_msgs::msg::TargetState;
using VehicleLocalPosition = px4_msgs::msg::VehicleLocalPosition;

class TargetEstimatorNode : public rclcpp::Node {
public:
    TargetEstimatorNode() : Node("target_estimator_node") {
        f_x_        = declare_parameter("f_x",               763.0);
        f_y_        = declare_parameter("f_y",               763.0);
        cx_         = declare_parameter("cx",                640.0);
        cy_         = declare_parameter("cy",                360.0);
        wingspan_   = declare_parameter("target_wingspan_m", 0.65);
        z_min_      = declare_parameter("depth_min_m",       5.0);
        z_max_      = declare_parameter("depth_max_m",       2000.0);
        double fc   = declare_parameter("vel_lpf_cutoff_hz", 20.0);
        double cam_pitch_deg = declare_parameter("camera_pitch_deg", 0.0);

        // IIR low-pass coefficient: alpha = exp(-2π·fc·dt), dt=1/120
        // Velocity is updated at the hawkeye publish rate (~120 Hz)
        alpha_lpf_ = std::exp(-2.0 * M_PI * fc / 120.0);

        // Camera → body FRD rotation: camera looks forward (+X body),
        // with optional pitch. For forward-looking camera at 0° pitch:
        //   X_body = Z_cam  (camera +Z → body +X = forward)
        //   Y_body = X_cam  (camera +X → body +Y = right)
        //   Z_body = Y_cam  (camera +Y → body +Z = down)
        // With additional pitch rotation about body Y-axis:
        const double p  = cam_pitch_deg * M_PI / 180.0;
        const double cp = std::cos(p), sp = std::sin(p);
        // R_cam2body: maps camera frame to body FRD
        R_cam2body_ << cp,  0.0, sp,
                       0.0, 1.0, 0.0,
                       -sp, 0.0, cp;
        // Multiply by base transform (camera +Z = forward in body +X)
        Eigen::Matrix3d R_base;
        R_base << 0, 0, 1,
                  1, 0, 0,
                  0, 1, 0;
        R_cam2body_ = R_cam2body_ * R_base;

        // Body FRD → NED: identity rotation when vehicle is level (yaw=0)
        // In simulation the interceptor starts at yaw=0 (facing North)
        // VehicleLocalPosition provides attitude but we approximate with
        // a fixed rotation here; vtmpc_node re-solves every 150ms so small
        // heading errors self-correct quickly.
        // For a full implementation, fuse with IVHE R_nom.
        R_body2ned_ = Eigen::Matrix3d::Identity();

        auto qos = rclcpp::QoS(rclcpp::SensorDataQoS());
        hawkeye_sub_ = create_subscription<TargetState>(
            "hawkeye/track", 10,
            [this](const TargetState::SharedPtr msg) { hawkeye_cb(msg); });

        pos_sub_ = create_subscription<VehicleLocalPosition>(
            "fmu/out/vehicle_local_position_v1", qos,
            [this](const VehicleLocalPosition::SharedPtr msg) {
                // Extract vehicle heading for R_body2ned update
                std::lock_guard<std::mutex> lk(mtx_);
                double yaw = msg->heading;
                const double cy = std::cos(yaw), sy = std::sin(yaw);
                R_body2ned_ <<  cy, -sy, 0,
                                sy,  cy, 0,
                                0,   0,  1;
                interceptor_ned_[0] = msg->x;
                interceptor_ned_[1] = msg->y;
                interceptor_ned_[2] = msg->z;
            });

        pub_ = create_publisher<TargetState>("target/estimated_state", 10);

        RCLCPP_INFO(get_logger(),
            "TargetEstimator  fx=%.1f  wingspan=%.2fm  depth=[%.1f,%.1f]m",
            f_x_, wingspan_, z_min_, z_max_);
    }

private:
    // ── Parameters ────────────────────────────────────────────────────────────
    double f_x_, f_y_, cx_, cy_, wingspan_, z_min_, z_max_, alpha_lpf_;

    // ── State ─────────────────────────────────────────────────────────────────
    std::array<double, 3> pos_ned_  = {0, 0, 0};
    std::array<double, 3> vel_ned_  = {0, 0, 0};
    std::array<double, 3> vel_filt_ = {0, 0, 0};   // IIR-filtered velocity
    std::array<double, 3> interceptor_ned_ = {0, 0, 0};
    double last_t_ = 0.0;
    bool initialized_ = false;

    Eigen::Matrix3d R_cam2body_;
    Eigen::Matrix3d R_body2ned_;
    std::mutex mtx_;

    // ── ROS handles ───────────────────────────────────────────────────────────
    rclcpp::Subscription<TargetState>::SharedPtr hawkeye_sub_;
    rclcpp::Subscription<VehicleLocalPosition>::SharedPtr pos_sub_;
    rclcpp::Publisher<TargetState>::SharedPtr pub_;

    // ── Callback ──────────────────────────────────────────────────────────────
    void hawkeye_cb(const TargetState::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);

        const double x_px = msg->position[0];
        const double y_px = msg->position[1];
        const double w_px = msg->position[2];   // bounding-box width

        // Step 1: depth estimation
        double z_est = (w_px > 1.0) ? (f_x_ * wingspan_ / w_px) : 50.0;
        z_est = std::clamp(z_est, z_min_, z_max_);

        // Step 2: back-project to camera frame
        const double X_c = (x_px - cx_) * z_est / f_x_;
        const double Y_c = (y_px - cy_) * z_est / f_y_;
        const Eigen::Vector3d p_cam(X_c, Y_c, z_est);

        // Step 3: rotate camera → body FRD → NED
        const Eigen::Vector3d p_body = R_cam2body_ * p_cam;
        // Target position in NED = interceptor NED + rotated vector
        const Eigen::Vector3d p_ned_abs =
            Eigen::Vector3d(interceptor_ned_[0], interceptor_ned_[1], interceptor_ned_[2])
            + R_body2ned_ * p_body;

        // Step 4: velocity — finite-diff + IIR low-pass
        const double t_now = now().nanoseconds() * 1e-9;
        if (initialized_) {
            const double dt = std::clamp(t_now - last_t_, 1e-4, 0.05);
            for (int d = 0; d < 3; d++) {
                const double v_raw = (p_ned_abs(d) - pos_ned_[d]) / dt;
                vel_filt_[d] = alpha_lpf_ * vel_filt_[d] + (1.0 - alpha_lpf_) * v_raw;
            }
        }
        last_t_ = t_now;
        initialized_ = true;

        for (int d = 0; d < 3; d++) pos_ned_[d] = p_ned_abs(d);

        // Publish
        TargetState out{};
        out.header.stamp    = msg->header.stamp;
        out.header.frame_id = "ned";
        out.position        = {static_cast<float>(pos_ned_[0]),
                               static_cast<float>(pos_ned_[1]),
                               static_cast<float>(pos_ned_[2])};
        out.velocity        = {static_cast<float>(vel_filt_[0]),
                               static_cast<float>(vel_filt_[1]),
                               static_cast<float>(vel_filt_[2])};
        out.acceleration    = {0.0f, 0.0f, 0.0f};
        pub_->publish(out);
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TargetEstimatorNode>());
    rclcpp::shutdown();
    return 0;
}
