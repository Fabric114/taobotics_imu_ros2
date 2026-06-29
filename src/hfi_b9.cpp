#include "taobotics_imu/hfi_b9.hpp"
#include <chrono>
#include <iostream>
#include <cstring> // for memcpy

namespace taobotics_imu {

int16_t to_int16(uint8_t low, uint8_t high) {
    return static_cast<int16_t>((high << 8) | low);
}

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
    while (rx_buffer_.size() >= 11) {
        if (rx_buffer_[0] != 0x55) {
            rx_buffer_.erase(rx_buffer_.begin());
            continue;
        }

        std::vector<uint8_t> packet(rx_buffer_.begin(), rx_buffer_.begin() + 11);

        if (!check_sum_b9(packet)) {
            RCLCPP_WARN(get_logger(), "B9 checksum failed");
            rx_buffer_.erase(rx_buffer_.begin());
            continue;
        }

        parse_b9_packet(packet);

        rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + 11);
    }
}

bool IMUNode::check_sum_b9(const std::vector<uint8_t>& packet) {
    uint8_t sum = 0;
    for (int i = 0; i < 10; ++i) {
        sum += packet[i];
    }
    return sum == packet[10];
}

void IMUNode::parse_b9_packet(const std::vector<uint8_t>& packet) {
    int16_t x = to_int16(packet[2], packet[3]);
    int16_t y = to_int16(packet[4], packet[5]);
    int16_t z = to_int16(packet[6], packet[7]);

    switch (packet[1]) {
        case 0x51:
            acceleration_[0] = x / 32768.0 * 16.0 * 9.8;
            acceleration_[1] = y / 32768.0 * 16.0 * 9.8;
            acceleration_[2] = z / 32768.0 * 16.0 * 9.8;
            got_acc_ = true;
            break;

        case 0x52:
            angular_velocity_[0] = x / 32768.0 * 2000.0 * M_PI / 180.0;
            angular_velocity_[1] = y / 32768.0 * 2000.0 * M_PI / 180.0;
            angular_velocity_[2] = z / 32768.0 * 2000.0 * M_PI / 180.0;
            got_gyro_ = true;
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "B9 angle degree: x=%.2f y=%.2f z=%.2f",
                angle_degree_[0], angle_degree_[1], angle_degree_[2]
            );
            break;

        case 0x53:
            double roll_deg  = x / 32768.0 * 180.0;
            double pitch_deg = y / 32768.0 * 180.0;
            double yaw_deg   = z / 32768.0 * 180.0;

            angle_degree_[0] = roll_deg;
            angle_degree_[1] = pitch_deg;
            angle_degree_[2] = yaw_deg;
            got_angle_ = true;
            break;

        case 0x54:
            magnetometer_[0] = x;
            magnetometer_[1] = y;
            magnetometer_[2] = z;
            got_mag_ = true;
            break;

        default:
            RCLCPP_WARN(get_logger(), "Unknown B9 packet type: 0x%02X", packet[1]);
            break;
    }

    if (got_acc_ && got_gyro_ && got_angle_) {
        publish_data();
        got_acc_ = got_gyro_ = got_angle_ = got_mag_ = false;
    }
}

void IMUNode::publish_data() {
    auto current_time = this->now();
    
    sensor_msgs::msg::Imu imu_msg;
    imu_msg.header.stamp = current_time;
    imu_msg.header.frame_id = frame_id_;

    double r = angle_degree_[0] * M_PI / 180.0;
    double p = angle_degree_[1] * M_PI / 180.0;
    double y = angle_degree_[2] * M_PI / 180.0;
    
    imu_msg.orientation = to_quaternion(r, p, y);

    imu_msg.angular_velocity.x = angular_velocity_[0];
    imu_msg.angular_velocity.y = angular_velocity_[1];
    imu_msg.angular_velocity.z = angular_velocity_[2];

    double ax = acceleration_[0];
    double ay = acceleration_[1];
    double az = acceleration_[2];

    imu_msg.angular_velocity.x = angular_velocity_[0];
    imu_msg.angular_velocity.y = angular_velocity_[1];
    imu_msg.angular_velocity.z = angular_velocity_[2];

    imu_msg.linear_acceleration.x = acceleration_[0];
    imu_msg.linear_acceleration.y = acceleration_[1];
    imu_msg.linear_acceleration.z = acceleration_[2];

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