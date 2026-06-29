#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <serial_driver/serial_driver.hpp>
#include <io_context/io_context.hpp>

#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <geometry_msgs/msg/quaternion.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace taobotics_imu {

class IMUNode : public rclcpp::Node {
public:
    explicit IMUNode(const rclcpp::NodeOptions & options);
    ~IMUNode();

private:
    using SerialPort = drivers::serial_driver::SerialPort;
    using SerialPortConfig = drivers::serial_driver::SerialPortConfig;
    using IoContext = drivers::common::IoContext;

    // ------------------ Methods ------------------
    void receive_callback(const std::vector<uint8_t> & data, const size_t & size);
    void process_buffer();
    bool check_sum_b9(const std::vector<uint8_t> & packet);
    void parse_b9_packet(const std::vector<uint8_t> & packet);
    void publish_data();

    geometry_msgs::msg::Quaternion to_quaternion(double roll, double pitch, double yaw);

    // ------------------ Config ------------------
    std::string port_;
    std::string frame_id_;
    int baudrate_;
    bool gra_normalization_;

    // ------------------ Core ------------------
    std::unique_ptr<IoContext> io_context_;
    std::shared_ptr<SerialPort> serial_;

    // ------------------ Data Buffer ------------------
    std::vector<uint8_t> rx_buffer_;
    std::mutex buffer_mutex_;

    // ------------------ ROS Publishers ------------------
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;

    // ------------------ B9 Receive Flags ------------------
    bool got_acc_ = false;
    bool got_gyro_ = false;
    bool got_angle_ = false;
    bool got_mag_ = false;

    // ------------------ IMU State ------------------
    std::array<double, 3> angular_velocity_ = {0.0, 0.0, 0.0};
    std::array<double, 3> acceleration_ = {0.0, 0.0, 0.0};
    std::array<double, 3> magnetometer_ = {0.0, 0.0, 0.0};
    std::array<double, 3> angle_degree_ = {0.0, 0.0, 0.0};
};

}  // namespace taobotics_imu