#include "taobotics_imu/hfi_a9.hpp"
#include <chrono>
#include <iostream>
#include <cstring> // for memcpy

namespace taobotics_imu {

IMUNode::IMUNode(const rclcpp::NodeOptions &options)
: Node("imu_node", options)
{
    // 1. Declare Parameters
    declare_parameter<std::string>("port", "/dev/ttyUSB0");
    declare_parameter<int>("baudrate", 921600);
    declare_parameter<bool>("gra_normalization", true);
    declare_parameter<std::string>("frame_id", "imu");

    // 2. Get Parameters
    get_parameter("port", port_);
    get_parameter("baudrate", baudrate_);
    get_parameter("gra_normalization", gra_normalization_);
    get_parameter("frame_id", frame_id_);

    // 3. Init Publishers
    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu", 10);
    mag_pub_ = this->create_publisher<sensor_msgs::msg::MagneticField>("mag", 10);

    // 4. Init Serial
    // The IoContext constructor automatically creates threads and starts the ASIO run loop.
    io_context_ = std::make_unique<IoContext>(1);
    
    SerialPortConfig config(
        baudrate_,
        drivers::serial_driver::FlowControl::NONE,
        drivers::serial_driver::Parity::NONE,
        drivers::serial_driver::StopBits::ONE
    );

    try {
        serial_ = std::make_shared<SerialPort>(*io_context_, port_, config);
        serial_->open();
        
        // Register the callback
        serial_->async_receive(
            std::bind(&IMUNode::receive_callback, this, std::placeholders::_1, std::placeholders::_2)
        );

        RCLCPP_INFO(get_logger(), "IMU serial opened: %s @ %d", port_.c_str(), baudrate_);
    } catch (const std::exception &ex) {
        RCLCPP_ERROR(get_logger(), "Failed to open serial port: %s", ex.what());
    }
}

IMUNode::~IMUNode() {
    if (serial_) {
        serial_->close();
    }
    if (io_context_) {
        io_context_->waitForExit();
    }
}

void IMUNode::receive_callback(const std::vector<uint8_t> & data, const size_t & size) {
    std::lock_guard<std::mutex> lock(buffer_mutex_);
    rx_buffer_.insert(rx_buffer_.end(), data.begin(), data.begin() + size);
    process_buffer();
}

void IMUNode::process_buffer() {
    while (rx_buffer_.size() >= 5) {
        if (rx_buffer_[0] != 0xAA || rx_buffer_[1] != 0x55) {
            rx_buffer_.erase(rx_buffer_.begin());
            continue;
        }

        uint8_t payload_len = rx_buffer_[2];
        size_t total_packet_len = payload_len + 5; 
        if (rx_buffer_.size() < total_packet_len) {
            return;
        }

        uint8_t check_byte_1 = rx_buffer_[total_packet_len - 2];
        uint8_t check_byte_2 = rx_buffer_[total_packet_len - 1];

        if (check_sum(rx_buffer_, 2, total_packet_len - 4, check_byte_1, check_byte_2)) {
            if (payload_len == 0x2c) {
                parse_packet_0x2c(rx_buffer_);
            } else if (payload_len == 0x14) {
                parse_packet_0x14(rx_buffer_);
            }
            publish_data();
        } else {
             RCLCPP_WARN(get_logger(), "Checksum failed");
        }

        rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + total_packet_len);
    }
}

bool IMUNode::check_sum(const std::vector<uint8_t>& data, size_t start, size_t len, uint8_t check0, uint8_t check1) {
    uint16_t crc = 0xFFFF;
    for (size_t i = start; i < start + len; ++i) {
        crc ^= data[i];
        for (int j = 0; j < 8; ++j) {
            if ((crc & 1) != 0) {
                crc >>= 1;
                crc ^= 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    uint16_t calc_swapped = ((crc & 0xFF) << 8) | (crc >> 8);
    uint16_t received = (check0 << 8) | check1;
    return calc_swapped == received;
}

void IMUNode::parse_packet_0x2c(const std::vector<uint8_t>& packet) {
    float values[10];
    // Data starts at offset 7
    std::memcpy(values, &packet[7], 10 * sizeof(float));
    angular_velocity_ = {values[1], values[2], values[3]};
    acceleration_     = {values[4], values[5], values[6]};
    magnetometer_     = {values[7], values[8], values[9]};
}

void IMUNode::parse_packet_0x14(const std::vector<uint8_t>& packet) {
    float values[4];
    std::memcpy(values, &packet[7], 4 * sizeof(float));
    angle_degree_ = {values[1], values[2], values[3]};
}

void IMUNode::publish_data() {
    auto current_time = this->now();
    
    sensor_msgs::msg::Imu imu_msg;
    imu_msg.header.stamp = current_time;
    imu_msg.header.frame_id = frame_id_;

    double r = angle_degree_[0] * M_PI / 180.0;
    double p = angle_degree_[1] * M_PI / 180.0;
    double y = angle_degree_[2] * M_PI / 180.0;
    
    imu_msg.orientation = to_quaternion(r, -p, -y);

    imu_msg.angular_velocity.x = angular_velocity_[0];
    imu_msg.angular_velocity.y = angular_velocity_[1];
    imu_msg.angular_velocity.z = angular_velocity_[2];

    double ax = acceleration_[0];
    double ay = acceleration_[1];
    double az = acceleration_[2];

    double scale_factor = -9.8;
    if (gra_normalization_) {
        double acc_k = std::sqrt(ax*ax + ay*ay + az*az);
        if (acc_k == 0) acc_k = 1.0;
        scale_factor = -9.8 / acc_k;
    }

    imu_msg.linear_acceleration.x = ax * scale_factor;
    imu_msg.linear_acceleration.y = ay * scale_factor;
    imu_msg.linear_acceleration.z = az * scale_factor;

    sensor_msgs::msg::MagneticField mag_msg;
    mag_msg.header.stamp = current_time;
    mag_msg.header.frame_id = frame_id_;
    mag_msg.magnetic_field.x = magnetometer_[0];
    mag_msg.magnetic_field.y = magnetometer_[1];
    mag_msg.magnetic_field.z = magnetometer_[2];

    imu_pub_->publish(imu_msg);
    mag_pub_->publish(mag_msg);
}

geometry_msgs::msg::Quaternion IMUNode::to_quaternion(double roll, double pitch, double yaw) {
    geometry_msgs::msg::Quaternion q;
    double cy = std::cos(yaw * 0.5);
    double sy = std::sin(yaw * 0.5);
    double cp = std::cos(pitch * 0.5);
    double sp = std::sin(pitch * 0.5);
    double cr = std::cos(roll * 0.5);
    double sr = std::sin(roll * 0.5);

    q.w = cy * cp * cr + sy * sp * sr;
    q.x = cy * cp * sr - sy * sp * cr;
    q.y = sy * cp * sr + cy * sp * cr;
    q.z = sy * cp * cr - cy * sp * sr;
    return q;
}

} // namespace taobotics_imu

RCLCPP_COMPONENTS_REGISTER_NODE(taobotics_imu::IMUNode)