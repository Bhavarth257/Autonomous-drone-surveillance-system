/**
 * @file command_node.cpp
 * @brief Vehicle state management node
 * 
 * Handles arm/disarm, takeoff, land, RTL, hold, and offboard mode commands.
 * Separate from control_node which handles flight control setpoints.
 * 
 * Command topics: /command/{arm, takeoff, land, rtl, hold, offboard}
 */

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32.hpp>

using namespace std::chrono_literals;

/**
 * @class CommandNode
 * @brief ROS2 node for vehicle state management and command execution.
 * 
 * Handles high-level vehicle commands including arming, takeoff, landing,
 * return-to-launch, hold mode, and offboard mode switching.
 */
class CommandNode : public rclcpp::Node {
public:
    /**
     * @brief Constructor for CommandNode.
     * 
     * Initializes publishers and subscribers for vehicle command topics.
     */
    CommandNode() : Node("command_node") {
        // Declare target_system parameter for multi-vehicle support
        // PX4 accepts VehicleCommand messages only if their target_system 
        // field is zero (broadcast) or coincides with MAV_SYS_ID
        // px4_instance=0 is MAV_SYS_ID=1, px4_instance=1 is MAV_SYS_ID=2, etc.
        target_system_ = this->declare_parameter<int>("target_system", 1);
        
        auto qos = rclcpp::QoS(rclcpp::SensorDataQoS());
        
        vehicle_cmd_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>(
            "/fmu/in/vehicle_command", qos);
        
        // Command subscriptions
        arm_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/command/arm", 10,
            [this](const std_msgs::msg::Bool::SharedPtr msg) {
                msg->data ? arm() : disarm();
            });
        
        takeoff_sub_ = create_subscription<std_msgs::msg::Float32>(
            "/command/takeoff", 10,
            [this](const std_msgs::msg::Float32::SharedPtr msg) {
                takeoff(msg->data);
            });
        
        land_sub_ = create_subscription<std_msgs::msg::Empty>(
            "/command/land", 10,
            [this](const std_msgs::msg::Empty::SharedPtr) {
                land();
            });
        
        rtl_sub_ = create_subscription<std_msgs::msg::Empty>(
            "/command/rtl", 10,
            [this](const std_msgs::msg::Empty::SharedPtr) {
                rtl();
            });
        
        hold_sub_ = create_subscription<std_msgs::msg::Empty>(
            "/command/hold", 10,
            [this](const std_msgs::msg::Empty::SharedPtr) {
                hold();
            });
        
        offboard_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/command/offboard", 10,
            [this](const std_msgs::msg::Bool::SharedPtr msg) {
                msg->data ? enable_offboard() : disable_offboard();
            });
        
        RCLCPP_INFO(get_logger(), "Command node ready (target_system=%d)", target_system_);
    }

private:
    int target_system_;  ///< Target system ID for VehicleCommand (matches MAV_SYS_ID = px4_instance + 1)
    
    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_cmd_pub_;   ///< Publisher for PX4 vehicle commands
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr land_sub_;                ///< Subscriber for land commands
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr rtl_sub_;                 ///< Subscriber for RTL commands
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr hold_sub_;                ///< Subscriber for hold commands
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr arm_sub_;                  ///< Subscriber for arm/disarm commands
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr offboard_sub_;             ///< Subscriber for offboard mode commands
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr takeoff_sub_;           ///< Subscriber for takeoff commands
    
    
    /**
     * @brief Arm the vehicle.
     * 
     * Sends arm command to PX4.
     */
    void arm() {
        send_vehicle_command(
            px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
        RCLCPP_INFO(get_logger(), "Arm");
    }
    
    /**
     * @brief Disarm the vehicle.
     * 
     * Sends disarm command to PX4.
     */
    void disarm() {
        send_vehicle_command(
            px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0f);
        RCLCPP_INFO(get_logger(), "Disarm");
    }
    
    /**
     * @brief Command vehicle to takeoff.
     * 
     * @param altitude Target takeoff altitude in meters
     */
    void takeoff(float altitude) {
        send_vehicle_command(
            px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_TAKEOFF,
            0.0f, 0.0f, 0.0f, NAN, NAN, NAN, altitude);
        RCLCPP_INFO(get_logger(), "Takeoff %.2fm", altitude);
    }
    
    /**
     * @brief Command vehicle to land.
     * 
     * Sends land command to PX4.
     */
    void land() {
        send_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
        RCLCPP_INFO(get_logger(), "Land");
    }
    
    /**
     * @brief Command vehicle to return to launch.
     * 
     * Sends RTL command to PX4.
     */
    void rtl() {
        send_vehicle_command(
            px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH);
        RCLCPP_INFO(get_logger(), "RTL");
    }
    
    /**
     * @brief Command vehicle to hold position.
     * 
     * Sends hold mode command to PX4.
     */
    void hold() {
        send_vehicle_command(
            px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 3.0f);
        RCLCPP_INFO(get_logger(), "Hold");
    }
    
    /**
     * @brief Enable offboard control mode.
     * 
     * Switches vehicle to offboard mode for external control.
     */
    void enable_offboard() {
        send_vehicle_command(
            px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
        RCLCPP_INFO(get_logger(), "Offboard enabled");
    }
    
    /**
     * @brief Disable offboard control mode.
     * 
     * Switches vehicle back to hold mode.
     */
    void disable_offboard() {
        hold();
    }
    
    /**
     * @brief Send a vehicle command to PX4.
     * 
     * @param command PX4 command ID
     * @param param1 Command parameter 1 (default: 0.0)
     * @param param2 Command parameter 2 (default: 0.0)
     * @param param3 Command parameter 3 (default: 0.0)
     * @param param4 Command parameter 4 (default: 0.0)
     * @param param5 Command parameter 5 (default: 0.0)
     * @param param6 Command parameter 6 (default: 0.0)
     * @param param7 Command parameter 7 (default: 0.0)
     */
    void send_vehicle_command(
        uint16_t command,
        float param1 = 0.0f,
        float param2 = 0.0f,
        float param3 = 0.0f,
        float param4 = 0.0f,
        float param5 = 0.0f,
        float param6 = 0.0f,
        float param7 = 0.0f)
    {
        px4_msgs::msg::VehicleCommand msg{};
        msg.timestamp = this->now().nanoseconds() / 1000;
        msg.command = command;
        msg.param1 = param1;
        msg.param2 = param2;
        msg.param3 = param3;
        msg.param4 = param4;
        msg.param5 = param5;
        msg.param6 = param6;
        msg.param7 = param7;
        msg.target_system = static_cast<uint8_t>(target_system_);
        msg.target_component = 1;
        msg.source_system = 255;  // External controller (GCS convention)
        msg.source_component = 1;
        msg.from_external = true;
        vehicle_cmd_pub_->publish(msg);
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CommandNode>());
    rclcpp::shutdown();
    return 0;
}