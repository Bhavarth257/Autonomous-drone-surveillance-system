/**
 * @file control_node.cpp
 * @brief Flight control execution node
 * 

 * This node is part of the Control Layer.
 * Receives setpoints and forwards them to PX4 with minimal processing. 
 * It does not handle vehicle state management (arm/disarm/land).
 * 
 * Separation of Concerns:
 * - control_node:         Flight control setpoints (position, velocity, trajectory, attitude, rates)
 * - command_node:         Vehicle state commands (arm, disarm, takeoff, land, RTL)
 */

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_rates_setpoint.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <mutex>
#include <cmath>

using namespace std::chrono_literals;
using namespace px4_msgs::msg;

/**
 * @class FlightControlNode
 * @brief Pure execution control node - forwards valid commands directly to PX4
 * 
 * This is the control setpoint execution layer. It does not handle:
 * - Arming/disarming (use command_node)
 * - Takeoff/landing (use command_node)
 * - Mode switching to non-offboard modes (use command_node)
 * 
 * It only handles:
 * - Receiving control setpoints from /control/ topics
 * - Forwarding them to PX4 via /fmu/in/ topics
 * - Managing control mode transitions between the 5 control modes
 * - Timeout detection and hover failsafe
 */
class FlightControlNode : public rclcpp::Node {

public:
    FlightControlNode() : Node("flight_control_node") 
    {
        // Initialize timeout tracking to current time
        // Each mode tracks its own timeout independently
        last_position_time_ = this->now();
        last_velocity_time_ = this->now();
        last_trajectory_time_ = this->now();
        last_attitude_time_ = this->now();
        last_rates_time_ = this->now();
        
        auto qos = rclcpp::QoS(rclcpp::SensorDataQoS());

        initialize_publishers(qos);
        initialize_subscriptions(qos);
        
        // Main control loop at 100Hz (10ms period)
        // This publishes offboard control mode continuously and executes active setpoints
        control_timer_ = create_wall_timer(10ms, [this]() { control_cycle(); });
        
        RCLCPP_INFO(get_logger(), "/control/position   (stable)");
        RCLCPP_INFO(get_logger(), "/control/velocity   (smooth)");
        RCLCPP_INFO(get_logger(), "/control/trajectory (aggressive)");
        RCLCPP_INFO(get_logger(), "/control/attitude   (advanced)");
        RCLCPP_INFO(get_logger(), "/control/rates      (expert)");
    }

private:

// Control Modes
    
    /**
     * @enum ControlMode
     * @brief Five control modes representing different control abstractions.
     * 
     * Mode is automatically selected based on which /control/ topic receives data.
     */
    enum class ControlMode { 
        IDLE,       ///< No active control - waiting for first setpoint
        POSITION,   ///< Position control - stable, auto-hold
        VELOCITY,   ///< Velocity control - smooth, requires continuous input
        TRAJECTORY, ///< Full trajectory - aggressive with feedforward
        ATTITUDE,   ///< Attitude control - orientation + manual thrust
        RATES       ///< Rate control - angular velocities, highly unstable
    };
    
    // State Variables
    
    ControlMode control_mode_ = ControlMode::IDLE; ///< Current active control mode
    
    /**
     * @brief Setpoint storage for each control mode.
     * 
     * Only the active mode's setpoint is published.
     * Old mode setpoints are retained but not published after mode switch.
     */
    TrajectorySetpoint::SharedPtr position_sp_;    ///< Position mode setpoint
    TrajectorySetpoint::SharedPtr velocity_sp_;    ///< Velocity mode setpoint
    TrajectorySetpoint::SharedPtr trajectory_sp_;  ///< Trajectory mode setpoint
    VehicleAttitudeSetpoint::SharedPtr attitude_sp_; ///< Attitude mode setpoint
    VehicleRatesSetpoint::SharedPtr rates_sp_;     ///< Rate mode setpoint
    
    /**
     * @brief Timeout tracking - independent per mode.
     * 
     * Each mode's timeout is only checked when that mode is ACTIVE.
     * This prevents false timeouts when switching modes mid-flight.
     */
    rclcpp::Time last_position_time_;   ///< Last position setpoint timestamp
    rclcpp::Time last_velocity_time_;   ///< Last velocity setpoint timestamp
    rclcpp::Time last_trajectory_time_; ///< Last trajectory setpoint timestamp
    rclcpp::Time last_attitude_time_;   ///< Last attitude setpoint timestamp
    rclcpp::Time last_rates_time_;      ///< Last rate setpoint timestamp
    static constexpr int64_t SETPOINT_TIMEOUT_MS = 500; ///< Setpoint timeout in milliseconds
    
    /**
     * @brief Current vehicle state for hover failsafe.
     * 
     * Updated continuously from vehicle position feedback.
     * Used to create position hold setpoint when timeout occurs.
     */
    std::array<float, 3> current_position_{0.0f, 0.0f, 0.0f}; ///< Current vehicle position (NED)
    float current_yaw_ = 0.0f;         ///< Current vehicle yaw angle
    bool position_valid_ = false;      ///< Position estimate validity flag
    
    /**
     * @brief Thread-safe access protection.
     * 
     * Each control mode and shared state has its own mutex
     * to allow concurrent reads/writes without blocking.
     */
    std::mutex state_mutex_;            ///< Protects control_mode_ state
    std::mutex position_mutex_;         ///< Protects position setpoint
    std::mutex velocity_mutex_;         ///< Protects velocity setpoint
    std::mutex trajectory_mutex_;       ///< Protects trajectory setpoint
    std::mutex attitude_mutex_;         ///< Protects attitude setpoint
    std::mutex rates_mutex_;            ///< Protects rate setpoint
    std::mutex vehicle_position_mutex_; ///< Protects vehicle position feedback
    
    // Interfaces
    
    /**
     * @brief Publishers to PX4.
     */
    rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_pub_;  ///< Offboard control mode publisher
    rclcpp::Publisher<TrajectorySetpoint>::SharedPtr trajectory_pub_;         ///< Trajectory setpoint publisher
    rclcpp::Publisher<VehicleAttitudeSetpoint>::SharedPtr attitude_pub_;      ///< Attitude setpoint publisher
    rclcpp::Publisher<VehicleRatesSetpoint>::SharedPtr rates_pub_;            ///< Rate setpoint publisher
    
    /**
     * @brief Subscriptions from external control sources.
     * 
     * Each /control/ topic maps to one control mode.
     */
    rclcpp::Subscription<TrajectorySetpoint>::SharedPtr position_sub_;        ///< Position control subscriber
    rclcpp::Subscription<TrajectorySetpoint>::SharedPtr velocity_sub_;        ///< Velocity control subscriber
    rclcpp::Subscription<TrajectorySetpoint>::SharedPtr trajectory_sub_;      ///< Trajectory control subscriber
    rclcpp::Subscription<VehicleAttitudeSetpoint>::SharedPtr attitude_sub_;   ///< Attitude control subscriber
    rclcpp::Subscription<VehicleRatesSetpoint>::SharedPtr rates_sub_;         ///< Rate control subscriber
    
    /**
     * @brief Vehicle feedback for failsafe.
     * 
     * We need current position to create hover setpoint on timeout.
     */
    rclcpp::Subscription<VehicleLocalPosition>::SharedPtr vehicle_position_sub_; ///< Vehicle position feedback subscriber
    
    /**
     * @brief Main control loop timer (100 Hz).
     */
    rclcpp::TimerBase::SharedPtr control_timer_; ///< Control cycle timer
    
    // Initialization
    
    /**
     * @brief Initialize publishers to PX4.
     * 
     * We publish:
     * - Offboard control mode (which control loop to activate)
     * - Control setpoints (trajectory, attitude, or rates)
     * 
     * @param qos Quality of Service settings for publishers
     */
    void initialize_publishers(const rclcpp::QoS &qos) {
        offboard_control_pub_ = create_publisher<OffboardControlMode>(
            "/fmu/in/offboard_control_mode", qos);
        trajectory_pub_ = create_publisher<TrajectorySetpoint>(
            "/fmu/in/trajectory_setpoint", qos);
        attitude_pub_ = create_publisher<VehicleAttitudeSetpoint>(
            "/fmu/in/vehicle_attitude_setpoint", qos);
        rates_pub_ = create_publisher<VehicleRatesSetpoint>(
            "/fmu/in/vehicle_rates_setpoint", qos);
    }
    
    /**
     * @brief Initialize subscriptions for control setpoints and vehicle feedback.
     * 
     * Control setpoint callbacks:
     * - Store the received setpoint
     * - Update timeout timestamp
     * - Switch mode if different from current
     * 
     * Mode switching is automatic, just publish to the desired /control/ topic
     * 
     * @param qos Quality of Service settings for subscriptions
     */
    void initialize_subscriptions(const rclcpp::QoS &qos) {
        
        // Position Control Mode
        position_sub_ = create_subscription<TrajectorySetpoint>(
            "/control/position", qos, [this](const TrajectorySetpoint::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(position_mutex_);
                position_sp_ = msg;
                last_position_time_ = this->now();
                
                // Automatic mode switching
                if(control_mode_ != ControlMode::POSITION) {
                    std::lock_guard<std::mutex> state_lock(state_mutex_);
                    control_mode_ = ControlMode::POSITION;
                    RCLCPP_INFO(get_logger(), "→ POSITION mode");
                }
            });
        
        // Velocity Control Mode
        velocity_sub_ = create_subscription<TrajectorySetpoint>(
            "/control/velocity", qos, [this](const TrajectorySetpoint::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(velocity_mutex_);
                velocity_sp_ = msg;
                last_velocity_time_ = this->now();
                
                if(control_mode_ != ControlMode::VELOCITY) {
                    std::lock_guard<std::mutex> state_lock(state_mutex_);
                    control_mode_ = ControlMode::VELOCITY;
                    RCLCPP_INFO(get_logger(), "→ VELOCITY mode");
                }
            });
        
        // Trajectory Control Mode
        trajectory_sub_ = create_subscription<TrajectorySetpoint>(
            "/control/trajectory", qos, [this](const TrajectorySetpoint::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(trajectory_mutex_);
                trajectory_sp_ = msg;
                last_trajectory_time_ = this->now();
                
                if(control_mode_ != ControlMode::TRAJECTORY) {
                    std::lock_guard<std::mutex> state_lock(state_mutex_);
                    control_mode_ = ControlMode::TRAJECTORY;
                    RCLCPP_INFO(get_logger(), "→ TRAJECTORY mode");
                }
            });
        
        // Attitude Control Mode
        attitude_sub_ = create_subscription<VehicleAttitudeSetpoint>(
            "/control/attitude", qos, [this](const VehicleAttitudeSetpoint::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(attitude_mutex_);
                attitude_sp_ = msg;
                last_attitude_time_ = this->now();
                
                if(control_mode_ != ControlMode::ATTITUDE) {
                    std::lock_guard<std::mutex> state_lock(state_mutex_);
                    control_mode_ = ControlMode::ATTITUDE;
                    RCLCPP_WARN(get_logger(), "→ ATTITUDE mode (manual thrust required)");
                }
            });
        
        // Rate Control Mode (Acro)
        rates_sub_ = create_subscription<VehicleRatesSetpoint>(
            "/control/rates", qos, [this](const VehicleRatesSetpoint::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(rates_mutex_);
                rates_sp_ = msg;
                last_rates_time_ = this->now();
                
                if(control_mode_ != ControlMode::RATES) {
                    std::lock_guard<std::mutex> state_lock(state_mutex_);
                    control_mode_ = ControlMode::RATES;
                    RCLCPP_WARN(get_logger(), "→ RATE mode (expert control)");
                }
            });
        
        // Vehicle Position Feedback (for hover failsafe)
        vehicle_position_sub_ = create_subscription<VehicleLocalPosition>(
            "/fmu/out/vehicle_local_position_v1", qos, [this](const VehicleLocalPosition::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(vehicle_position_mutex_);
                current_position_ = {msg->x, msg->y, msg->z};
                current_yaw_ = msg->heading;
                position_valid_ = msg->xy_valid && msg->z_valid;
            });
    }
    
    // Main Control Loop
    
    /**
     * @brief Main control cycle executed at 100Hz.
     * 
     * Publishes offboard control mode and executes active control mode with timeout checking.
     */
    void control_cycle() {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        auto current_time = this->now();
        
        // Always publish offboard control mode
        publish_control_mode();
        
        // Execute current control mode with timeout checking
        // Key: Only check timeout for the ACTIVE mode, not other modes
        switch(control_mode_) {
            case ControlMode::POSITION:
                handle_position_control(current_time);
                break;
                
            case ControlMode::VELOCITY:
                handle_velocity_control(current_time);
                break;
                
            case ControlMode::TRAJECTORY:
                handle_trajectory_control(current_time);
                break;
                
            case ControlMode::ATTITUDE:
                handle_attitude_control(current_time);
                break;
                
            case ControlMode::RATES:
                handle_rate_control(current_time);
                break;
                
            case ControlMode::IDLE:
                // No active control
                break;
        }
    }
    
    // Control Mode Handler
    
    /**
     * @brief Handle position control mode execution.
     * 
     * @param current_time Current ROS time for timeout checking
     */
    void handle_position_control(const rclcpp::Time &current_time) {
        auto time_since_last = (current_time - last_position_time_).seconds() * 1000.0;
        
        if(time_since_last < SETPOINT_TIMEOUT_MS) {
            std::lock_guard<std::mutex> lock(position_mutex_);
            if(position_sp_) {
                auto msg = *position_sp_;
                msg.timestamp = this->now().nanoseconds() / 1000;
                trajectory_pub_->publish(msg);
            }
        } else {
            if(position_sp_) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, 
                    "Position setpoint timeout (%.0f ms) - hover failsafe", time_since_last);
                trigger_hover_failsafe();
                position_sp_ = nullptr;
            }
        }
    }
    
    /**
     * @brief Handle velocity control mode execution.
     * 
     * @param current_time Current ROS time for timeout checking
     */
    void handle_velocity_control(const rclcpp::Time &current_time) {
        auto time_since_last = (current_time - last_velocity_time_).seconds() * 1000.0;
        
        if(time_since_last < SETPOINT_TIMEOUT_MS) {
            std::lock_guard<std::mutex> lock(velocity_mutex_);
            if(velocity_sp_) {
                auto msg = *velocity_sp_;
                msg.timestamp = this->now().nanoseconds() / 1000;
                trajectory_pub_->publish(msg);
            }
        } else {
            if(velocity_sp_) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, 
                    "Velocity setpoint timeout (%.0f ms) - hover failsafe", time_since_last);
                trigger_hover_failsafe();
                velocity_sp_ = nullptr;
            }
        }
    }
    
    /**
     * @brief Handle trajectory control mode execution.
     * 
     * @param current_time Current ROS time for timeout checking
     */
    void handle_trajectory_control(const rclcpp::Time &current_time) {
        auto time_since_last = (current_time - last_trajectory_time_).seconds() * 1000.0;
        
        if(time_since_last < SETPOINT_TIMEOUT_MS) {
            std::lock_guard<std::mutex> lock(trajectory_mutex_);
            if(trajectory_sp_) {
                auto msg = *trajectory_sp_;
                msg.timestamp = this->now().nanoseconds() / 1000;
                trajectory_pub_->publish(msg);
            }
        } else {
            if(trajectory_sp_) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, 
                    "Trajectory setpoint timeout (%.0f ms) - hover failsafe", time_since_last);
                trigger_hover_failsafe();
                trajectory_sp_ = nullptr;
            }
        }
    }
    
    /**
     * @brief Handle attitude control mode execution.
     * 
     * @param current_time Current ROS time for timeout checking
     */
    void handle_attitude_control(const rclcpp::Time &current_time) {
        auto time_since_last = (current_time - last_attitude_time_).seconds() * 1000.0;
        
        if(time_since_last < SETPOINT_TIMEOUT_MS) {
            std::lock_guard<std::mutex> lock(attitude_mutex_);
            if(attitude_sp_) {
                auto msg = *attitude_sp_;
                msg.timestamp = this->now().nanoseconds() / 1000;
                attitude_pub_->publish(msg);
            }
        } else {
            if(attitude_sp_) {
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, 
                    "Attitude setpoint timeout (%.0f ms) - switching to position hold", time_since_last);
                trigger_hover_failsafe();
                control_mode_ = ControlMode::POSITION;
                attitude_sp_ = nullptr;
            }
        }
    }
    
    /**
     * @brief Handle rate control mode execution.
     * 
     * @param current_time Current ROS time for timeout checking
     */
    void handle_rate_control(const rclcpp::Time &current_time) {
        auto time_since_last = (current_time - last_rates_time_).seconds() * 1000.0;
        
        if(time_since_last < SETPOINT_TIMEOUT_MS) {
            std::lock_guard<std::mutex> lock(rates_mutex_);
            if(rates_sp_) {
                auto msg = *rates_sp_;
                msg.timestamp = this->now().nanoseconds() / 1000;
                rates_pub_->publish(msg);
            }
        } else {
            if(rates_sp_) {
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, 
                    "Rate setpoint timeout (%.0f ms) - emergency position hold", time_since_last);
                trigger_hover_failsafe();
                control_mode_ = ControlMode::POSITION;
                rates_sp_ = nullptr;
            }
        }
    }
    
    // Offboard Control Mode Publisher
    
    /**
     * @brief Publish offboard control mode message.
     * 
     * Sets the appropriate control mode flags based on current active control mode.
     */
    void publish_control_mode() {
        OffboardControlMode msg{};
        msg.timestamp = this->now().nanoseconds() / 1000;
        
        switch(control_mode_) {
            case ControlMode::POSITION:
                msg.position = true;
                msg.velocity = false;
                msg.acceleration = false;
                msg.attitude = false;
                msg.body_rate = false;
                break;
                
            case ControlMode::VELOCITY:
                msg.position = false;
                msg.velocity = true;
                msg.acceleration = false;
                msg.attitude = false;
                msg.body_rate = false;
                break;
                
            case ControlMode::TRAJECTORY:
                if(trajectory_sp_) {
                    msg.position = !has_all_nans(trajectory_sp_->position);
                    msg.velocity = !has_all_nans(trajectory_sp_->velocity);
                    msg.acceleration = !has_all_nans(trajectory_sp_->acceleration);
                    msg.attitude = false;
                    msg.body_rate = false;
                }
                break;
                
            case ControlMode::ATTITUDE:
                msg.position = false;
                msg.velocity = false;
                msg.acceleration = false;
                msg.attitude = true;
                msg.body_rate = false;
                break;
                
            case ControlMode::RATES:
                msg.position = false;
                msg.velocity = false;
                msg.acceleration = false;
                msg.attitude = false;
                msg.body_rate = true;
                break;
                
            case ControlMode::IDLE:
                break;
        }
        
        offboard_control_pub_->publish(msg);
    }
    
    // Failsafe
    
    /**
     * @brief Trigger hover failsafe by creating position hold at current location.
     * 
     * Switches to position control mode and commands vehicle to hold current position.
     */
    void trigger_hover_failsafe() {
        std::lock_guard<std::mutex> pos_lock(vehicle_position_mutex_);
        
        if(!position_valid_) {
            RCLCPP_ERROR(get_logger(), "Cannot hover failsafe, no valid position");
            return;
        }
        
        // Create position hold at current location
        auto hover_sp = std::make_shared<TrajectorySetpoint>();
        hover_sp->timestamp = this->now().nanoseconds() / 1000;
        hover_sp->position = current_position_;
        hover_sp->velocity = {NAN, NAN, NAN};
        hover_sp->acceleration = {NAN, NAN, NAN};
        hover_sp->jerk = {NAN, NAN, NAN};
        hover_sp->yaw = current_yaw_;
        hover_sp->yawspeed = NAN;
        
        {
            std::lock_guard<std::mutex> lock(position_mutex_);
            position_sp_ = hover_sp;
            last_position_time_ = this->now();
        }
        
        control_mode_ = ControlMode::POSITION;
        
        RCLCPP_WARN(get_logger(), "Hover failsafe: holding [%.2f, %.2f, %.2f]",
            current_position_[0], current_position_[1], current_position_[2]);
    }
    
    // Helpers
    
    /**
     * @brief Check if all elements in an array are NaN.
     * 
     * @param arr Input array to check
     * @return true if all elements are NaN, false otherwise
     */
    bool has_all_nans(const std::array<float, 3>& arr) {
        return std::isnan(arr[0]) && std::isnan(arr[1]) && std::isnan(arr[2]);
    }
    
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<FlightControlNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}