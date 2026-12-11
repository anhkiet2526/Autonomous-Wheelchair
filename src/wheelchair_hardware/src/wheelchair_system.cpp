#include "wheelchair_hardware/wheelchair_system.hpp"

#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <errno.h>

#include <cmath>
#include <cstdlib>
#include <sstream>
#include <vector>
#include <string>
#include <exception>

#include "pluginlib/class_list_macros.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include <iomanip>
#include <locale>

namespace wheelchair_hardware
{

namespace
{
constexpr double PI = 3.14159265358979323846;
constexpr double SERIAL_TIMEOUT_SECONDS = 0.5;
constexpr auto CMD_TIMEOUT = std::chrono::milliseconds(200);
}

hardware_interface::CallbackReturn WheelchairSystem::on_init(
    const hardware_interface::HardwareInfo & info)
{
    if (hardware_interface::SystemInterface::on_init(info) !=
        hardware_interface::CallbackReturn::SUCCESS)
    {
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (info_.joints.size() != 2)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("WheelchairSystem"),
            "Expected exactly 2 wheel joints.");

        return hardware_interface::CallbackReturn::ERROR;
    }

    wheel_position_.assign(2, 0.0);
    wheel_velocity_.assign(2, 0.0);
    wheel_command_.assign(2, 0.0);

    try
    {
        serial_port_ = info_.hardware_parameters.at("serial_port");

        left_counts_per_revolution_ =
            std::stod(info_.hardware_parameters.at("left_counts_per_revolution"));

        right_counts_per_revolution_ =
            std::stod(info_.hardware_parameters.at("right_counts_per_revolution"));
    }
    catch (const std::exception &)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("WheelchairSystem"),
            "Missing or invalid hardware parameters.");

        return hardware_interface::CallbackReturn::ERROR;
    }

    if (left_counts_per_revolution_ <= 0.0 ||
        right_counts_per_revolution_ <= 0.0)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("WheelchairSystem"),
            "Counts per revolution must be greater than zero.");

        return hardware_interface::CallbackReturn::ERROR;
    }

    // ROS node
    imu_node_ = std::make_shared<rclcpp::Node>(
        "wheelchair_imu_hardware");

    // IMU publisher
    imu_publisher_ =
        imu_node_->create_publisher<sensor_msgs::msg::Imu>(
            "/imu/data",
            rclcpp::SensorDataQoS());

    // ODOM publisher
    odom_publisher_ =
        imu_node_->create_publisher<nav_msgs::msg::Odometry>(
            "/odom",
            10);

    // TF broadcaster
    tf_broadcaster_ =
        std::make_shared<tf2_ros::TransformBroadcaster>(
            imu_node_);

    RCLCPP_INFO(
        rclcpp::get_logger("WheelchairSystem"),
        "Hardware initialized. IMU + ODOM + TF enabled.");

    return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
WheelchairSystem::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> state_interfaces;

    for (std::size_t i = 0; i < 2; ++i)
    {
        state_interfaces.emplace_back(
            info_.joints[i].name,
            hardware_interface::HW_IF_POSITION,
            &wheel_position_[i]);

        state_interfaces.emplace_back(
            info_.joints[i].name,
            hardware_interface::HW_IF_VELOCITY,
            &wheel_velocity_[i]);
    }

    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
WheelchairSystem::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> command_interfaces;

    for (std::size_t i = 0; i < 2; ++i)
    {
        command_interfaces.emplace_back(
            info_.joints[i].name,
            hardware_interface::HW_IF_VELOCITY,
            &wheel_command_[i]);
    }

    return command_interfaces;
}

hardware_interface::CallbackReturn WheelchairSystem::on_activate(
    const rclcpp_lifecycle::State &)
{
    serial_fd_ = open(
        serial_port_.c_str(),
        O_RDWR | O_NOCTTY | O_NONBLOCK);

    if (serial_fd_ < 0)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("WheelchairSystem"),
            "Cannot open serial port: %s",
            serial_port_.c_str());

        return hardware_interface::CallbackReturn::ERROR;
    }

    termios tty{};

    if (tcgetattr(serial_fd_, &tty) != 0)
    {
        close_serial();
        return hardware_interface::CallbackReturn::ERROR;
    }

    cfmakeraw(&tty);

    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);

    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;

    if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0)
    {
        close_serial();
        return hardware_interface::CallbackReturn::ERROR;
    }

    tcflush(serial_fd_, TCIFLUSH);

    cmd_active_ = false;
    if (!send_velocity_command(0.0, 0.0))
    {
        return hardware_interface::CallbackReturn::ERROR;
    }

    // write() takes the latest command directly from this subscription.
    cmd_vel_sub_ = imu_node_->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel",
        rclcpp::QoS(1),
        [](geometry_msgs::msg::Twist::ConstSharedPtr) {});

    encoder_count_ = {0, 0};
    previous_encoder_count_ = {0, 0};

    wheel_position_ = {0.0, 0.0};
    wheel_velocity_ = {0.0, 0.0};

    gz_ = 0.0;

    odom_x_ = 0.0;
    odom_y_ = 0.0;
    odom_yaw_ = 0.0;
    odom_vx_ = 0.0;
    odom_wz_ = 0.0;

    first_read_ = true;
    data_received_ = false;
    odom_received_ = false;
    have_encoder_baseline_ = false;

    rx_buffer_.clear();

    last_read_time_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(
        rclcpp::get_logger("WheelchairSystem"),
        "Serial opened: %s",
        serial_port_.c_str());

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn WheelchairSystem::on_deactivate(
    const rclcpp_lifecycle::State &)
{
    cmd_vel_sub_.reset();
    cmd_active_ = false;

    const bool stop_sent =
        serial_fd_ < 0 || send_velocity_command(0.0, 0.0);
    close_serial();

    return stop_sent
        ? hardware_interface::CallbackReturn::SUCCESS
        : hardware_interface::CallbackReturn::ERROR;
}

// ======================================================
// PARSE DATA + ODOM
// ======================================================

bool WheelchairSystem::parse_serial_line(const std::string & line)
{
    std::stringstream ss(line);
    std::string field;
    std::vector<std::string> fields;

    while (std::getline(ss, field, ','))
    {
        fields.push_back(field);
    }

    if (fields.size() != 6)
    {
        return false;
    }

    try
    {
        // DATA,left_encoder,right_encoder,gz
        if (fields[0] == "DATA")
        {
            std::size_t p1 = 0;
            std::size_t p2 = 0;
            std::size_t p3 = 0;

            long long left = std::stoll(fields[1], &p1);
            long long right = std::stoll(fields[2], &p2);
            double gz = std::stod(fields[3], &p3);

            if (p1 != fields[1].size() ||
                p2 != fields[2].size() ||
                p3 != fields[3].size() ||
                !std::isfinite(gz))
            {
                return false;
            }

            encoder_count_[0] = left;
            encoder_count_[1] = right;

            gz_ = gz;

            data_received_ = true;

            return true;
        }

        // ODOM,x,y,yaw,vx,wz
        
	if (fields[0] == "ODOM")
	{


    	   std::size_t p1 = 0;
    	   std::size_t p2 = 0;
    	   std::size_t p3 = 0;
    	   std::size_t p4 = 0;
    	   std::size_t p5 = 0;
    	   const double x = std::stod(fields[1], &p1);
    	   const double y = std::stod(fields[2], &p2);
    	   const double yaw = std::stod(fields[3], &p3);
    	   const double vx = std::stod(fields[4], &p4);
    	   const double wz = std::stod(fields[5], &p5);
    	   
    	   if (p1 != fields[1].size() || p2 != fields[2].size() || p3 != fields[3].size() || p4 != fields[4].size() ||
               p5 != fields[5].size() || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) || !std::isfinite(vx) ||
               !std::isfinite(wz))
               
           {
           	return false;
           }
           
           odom_x_ = x;
           odom_y_ = y;
           odom_yaw_ = yaw;
           odom_vx_ = vx;
           odom_wz_ = wz;
           odom_received_ = true;
           return true;
        }      
       
    }
    catch (const std::exception &)
    {
        return false;
    }

    return false;
}

// ======================================================
// PUBLISH IMU
// ======================================================

void WheelchairSystem::publish_imu(const rclcpp::Time & time)
{
    if (!imu_publisher_)
    {
        return;
    }

    sensor_msgs::msg::Imu msg;

    msg.header.stamp = time;
    msg.header.frame_id = "imu_link";

    msg.orientation_covariance[0] = -1.0;

    msg.angular_velocity.x = 0.0;
    msg.angular_velocity.y = 0.0;
    msg.angular_velocity.z = gz_;


    msg.linear_acceleration_covariance[0] = -1.0;

    imu_publisher_->publish(msg);
}

// ======================================================
// PUBLISH ODOM + TF
// ======================================================

void WheelchairSystem::publish_odom(const rclcpp::Time & time)
{
    if (!odom_publisher_ || !tf_broadcaster_)
    {
        return;
    }

    // Tính quaternion từ yaw (rad)
    const double half_yaw = odom_yaw_ / 2.0;

    const double qz = std::sin(half_yaw);
    const double qw = std::cos(half_yaw);

    // =========================================
    // 1. PUBLISH ODOMETRY
    // =========================================

    nav_msgs::msg::Odometry odom;

    odom.header.stamp = time;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_footprint";

    // Vị trí xe
    odom.pose.pose.position.x = odom_x_;
    odom.pose.pose.position.y = odom_y_;
    odom.pose.pose.position.z = 0.0;

    // Hướng xe
    odom.pose.pose.orientation.x = 0.0;
    odom.pose.pose.orientation.y = 0.0;
    odom.pose.pose.orientation.z = qz;
    odom.pose.pose.orientation.w = qw;

    // Covariance của x, y, yaw
    odom.pose.covariance[0] = 0.01;   // x
    odom.pose.covariance[7] = 0.01;   // y
    odom.pose.covariance[35] = 0.02;  // yaw

    // Z, roll, pitch không được ước lượng trong odometry 2D.
    // Đặt covariance hữu hạn thay vì 0 để RTAB-Map không tạo information = inf.
    odom.pose.covariance[14] = 1.0;  // z
    odom.pose.covariance[21] = 1.0;  // roll
    odom.pose.covariance[28] = 1.0;  // pitch
    odom.twist.twist.linear.x = odom_vx_;
    odom.twist.twist.angular.z = odom_wz_;
    odom_publisher_->publish(odom);

    // =========================================
    // 2. BROADCAST TF
    // odom -> base_footprint
    // =========================================

    geometry_msgs::msg::TransformStamped transform;

    transform.header.stamp = time;
    transform.header.frame_id = "odom";
    transform.child_frame_id = "base_footprint";

    transform.transform.translation.x = odom_x_;
    transform.transform.translation.y = odom_y_;
    transform.transform.translation.z = 0.0;

    transform.transform.rotation.x = 0.0;
    transform.transform.rotation.y = 0.0;
    transform.transform.rotation.z = qz;
    transform.transform.rotation.w = qw;

    tf_broadcaster_->sendTransform(transform);
}

// ======================================================
// READ SERIAL
// ======================================================

hardware_interface::return_type WheelchairSystem::read(
    const rclcpp::Time & time,
    const rclcpp::Duration &)
{
    if (serial_fd_ < 0)
    {
        return hardware_interface::return_type::ERROR;
    }

    char buffer[256];

    while (true)
    {
        ssize_t bytes_read = ::read(
            serial_fd_,
            buffer,
            sizeof(buffer));

        if (bytes_read > 0)
        {
            rx_buffer_.append(
                buffer,
                static_cast<std::size_t>(bytes_read));
        }
        else
        {
            if (bytes_read < 0 &&
                errno != EAGAIN &&
                errno != EWOULDBLOCK &&
                errno != EINTR)
            {
                RCLCPP_ERROR(
                    rclcpp::get_logger("WheelchairSystem"),
                    "Serial read error: %s",
                    strerror(errno));

                return hardware_interface::return_type::ERROR;
            }

            break;
        }
    }

    if (rx_buffer_.size() > 4096)
    {
        rx_buffer_.clear();

        RCLCPP_WARN(
            rclcpp::get_logger("WheelchairSystem"),
            "Serial RX buffer overflow.");
    }

    std::size_t newline_pos;

    while ((newline_pos = rx_buffer_.find('\n')) != std::string::npos)
    {
        std::string line = rx_buffer_.substr(0, newline_pos);

        rx_buffer_.erase(0, newline_pos + 1);

        if (!line.empty() && line.back() == '\r')
        {
            line.pop_back();
        }

        parse_serial_line(line);
    }

    // Encoder + IMU
    if (data_received_)
    {
        const auto now = std::chrono::steady_clock::now();

        if (!have_encoder_baseline_)
        {
            previous_encoder_count_ = encoder_count_;

            wheel_position_[0] = 0.0;
            wheel_position_[1] = 0.0;

            wheel_velocity_[0] = 0.0;
            wheel_velocity_[1] = 0.0;

            have_encoder_baseline_ = true;
            first_read_ = false;
        }
        else
        {
            const double dt =
                std::chrono::duration<double>(
                    now - last_read_time_).count();

            const double delta_left =
                static_cast<double>(
                    encoder_count_[0] - previous_encoder_count_[0]);

            const double delta_right =
                static_cast<double>(
                    encoder_count_[1] - previous_encoder_count_[1]);

            const double left_angle =
                delta_left * 2.0 * PI /
                left_counts_per_revolution_;

            const double right_angle =
                delta_right * 2.0 * PI /
                right_counts_per_revolution_;

            wheel_position_[0] += left_angle;
            wheel_position_[1] += right_angle;

            if (dt > 0.0)
            {
                wheel_velocity_[0] = left_angle / dt;
                wheel_velocity_[1] = right_angle / dt;
            }

            previous_encoder_count_ = encoder_count_;
        }

        last_read_time_ = now;

        publish_imu(time);

        data_received_ = false;
    }

    // ODOM
    if (odom_received_)
    {
        publish_odom(time);
        odom_received_ = false;
    }

    // Serial timeout
    if (have_encoder_baseline_)
    {
        const double elapsed =
            std::chrono::duration<double>(
                std::chrono::steady_clock::now() -
                last_read_time_).count();

        if (elapsed > SERIAL_TIMEOUT_SECONDS)
        {
            wheel_velocity_[0] = 0.0;
            wheel_velocity_[1] = 0.0;
        }
    }

    return hardware_interface::return_type::OK;
}

bool WheelchairSystem::send_velocity_command(double v, double w)
{
    if (serial_fd_ < 0)
    {
        return false;
    }

    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::fixed << std::setprecision(3)
           << "CMD," << v << ',' << w << '\n';

    const std::string frame = stream.str();
    const ssize_t written = ::write(serial_fd_, frame.data(), frame.size());

    if (written == static_cast<ssize_t>(frame.size()))
    {	
        return true;
    }

    RCLCPP_ERROR(
        imu_node_->get_logger(),
        "Serial TX failed or was incomplete. Closing serial.");
    close_serial();
    return false;
}

hardware_interface::return_type WheelchairSystem::write(
    const rclcpp::Time &,
    const rclcpp::Duration &)
{
    if (serial_fd_ < 0 || !cmd_vel_sub_)
    {
        return hardware_interface::return_type::ERROR;
    }

    const auto now = std::chrono::steady_clock::now();
    geometry_msgs::msg::Twist msg;
    rclcpp::MessageInfo info;

    if (cmd_vel_sub_->take(msg, info))
    {
        const bool valid =
            std::isfinite(msg.linear.x) && std::isfinite(msg.angular.z);
        const double v = valid ? msg.linear.x : 0.0;
        const double w = valid ? msg.angular.z : 0.0;

        if (!send_velocity_command(v, w))
        {
            return hardware_interface::return_type::ERROR;
        }

        last_cmd_time_ = now;
        cmd_active_ = v != 0.0 || w != 0.0;
    }
    else if (cmd_active_ && now - last_cmd_time_ >= CMD_TIMEOUT)
    {
        cmd_active_ = false;

        if (!send_velocity_command(0.0, 0.0))
        {
            return hardware_interface::return_type::ERROR;
        }
    }

    return hardware_interface::return_type::OK;
}

void WheelchairSystem::close_serial()
{
    if (serial_fd_ >= 0)
    {
        close(serial_fd_);
        serial_fd_ = -1;
    }
}

}  // namespace wheelchair_hardware

PLUGINLIB_EXPORT_CLASS(
    wheelchair_hardware::WheelchairSystem,
    hardware_interface::SystemInterface
)
