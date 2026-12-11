#ifndef WHEELCHAIR_SYSTEM_HPP
#define WHEELCHAIR_SYSTEM_HPP

#include <string>
#include <vector>
#include <array>
#include <chrono>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rclcpp/macros.hpp"

#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/twist.hpp"

namespace wheelchair_hardware
{

class WheelchairSystem : public hardware_interface::SystemInterface
{
public:
    RCLCPP_SHARED_PTR_DEFINITIONS(WheelchairSystem)

    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareInfo & info) override;

    std::vector<hardware_interface::StateInterface>
    export_state_interfaces() override;

    std::vector<hardware_interface::CommandInterface>
    export_command_interfaces() override;

    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State & previous_state) override;

    hardware_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State & previous_state) override;

    hardware_interface::return_type read(
        const rclcpp::Time & time,
        const rclcpp::Duration & period) override;

    hardware_interface::return_type write(
        const rclcpp::Time & time,
        const rclcpp::Duration & period) override;

private:

    std::vector<double> wheel_position_;
    std::vector<double> wheel_velocity_;
    std::vector<double> wheel_command_;

    std::array<long long, 2> encoder_count_{{0, 0}};
    std::array<long long, 2> previous_encoder_count_{{0, 0}};

    std::string serial_port_;
    int serial_fd_ = -1;

    double left_counts_per_revolution_ = 0.0;
    double right_counts_per_revolution_ = 0.0;

    double gz_ = 0.0;

    // Odometry nhận từ xG26
    double odom_x_ = 0.0;
    double odom_y_ = 0.0;
    double odom_yaw_ = 0.0;
    double odom_vx_ = 0.0;
    double odom_wz_ = 0.0;

    std::string rx_buffer_;

    bool first_read_ = true;
    bool data_received_ = false;
    bool odom_received_ = false;

    std::chrono::steady_clock::time_point last_read_time_;
    bool have_encoder_baseline_ = false;

    rclcpp::Node::SharedPtr imu_node_;

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr
        imu_publisher_;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr
        odom_publisher_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    bool cmd_active_ = false;
    bool send_velocity_command(double v, double w);
    
    std::chrono::steady_clock::time_point last_cmd_time_{};

    std::shared_ptr<tf2_ros::TransformBroadcaster>
        tf_broadcaster_;

    bool parse_serial_line(const std::string & line);

    void publish_imu(const rclcpp::Time & time);

    void publish_odom(const rclcpp::Time & time);

    void close_serial();
};

}

#endif
