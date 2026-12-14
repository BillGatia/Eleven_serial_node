// FASTLIO2 里程计直接转串口：[x(m), y(m), yaw(deg)]，不做滤波或位姿补偿。
#include <eleven_serial_node/serial_mcu.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

namespace
{

constexpr uint8_t kPoseId = 0x01;
constexpr uint8_t kPayloadFloatCount = 3;
constexpr char kOdomTopic[] = "/fastlio2/lio_odom";
constexpr double kRadiansToDegrees = 180.0 / 3.14159265358979323846;
using PosePayload = std::array<float, kPayloadFloatCount>;

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
              "The serial protocol requires IEEE-754 float32");
static_assert(sizeof(PosePayload) == 12, "Pose payload must be 12 bytes");

void check_byte_order()
{
    const uint16_t value = 1;
    uint8_t first_byte = 0;
    std::memcpy(&first_byte, &value, sizeof(first_byte));
    if (first_byte != 1)
    {
        throw std::runtime_error("The serial protocol requires a little-endian platform");
    }
}

float checked_float(double value)
{
    const double max = static_cast<double>(std::numeric_limits<float>::max());
    if (!std::isfinite(value) || value < -max || value > max)
    {
        throw std::invalid_argument("x/y/yaw must be finite and within float32 range");
    }
    const float result = static_cast<float>(value);
    if (!std::isfinite(result))
    {
        throw std::invalid_argument("x/y/yaw cannot be encoded as finite float32");
    }
    return result;
}

PosePayload decode_pose(const nav_msgs::msg::Odometry& message)
{
    const auto& pose = message.pose.pose;
    const float x = checked_float(pose.position.x);
    const float y = checked_float(pose.position.y);
    const auto& q = pose.orientation;
    if (!std::isfinite(q.x) || !std::isfinite(q.y) ||
        !std::isfinite(q.z) || !std::isfinite(q.w))
    {
        throw std::invalid_argument("quaternion components must be finite");
    }
    // hypot 避免普通平方求和的中间溢出；非单位四元数先归一化。
    const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if (!std::isfinite(norm) || norm <= 0.0)
    {
        throw std::invalid_argument("quaternion norm must be finite and nonzero");
    }
    const tf2::Quaternion rotation(q.x / norm, q.y / norm, q.z / norm, q.w / norm);
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(rotation).getRPY(roll, pitch, yaw);
    return {x, y, checked_float(yaw * kRadiansToDegrees)};
}

class SerialLidarLink final : public rclcpp::Node
{
public:
    SerialLidarLink() : Node("serial_lidar_link")
    {
        rcl_interfaces::msg::ParameterDescriptor port_descriptor;
        port_descriptor.description = "Serial device path";
        port_descriptor.read_only = true;
        const auto port = declare_parameter<std::string>(
            "port", "/dev/ttyUSB0", port_descriptor);

        rcl_interfaces::msg::ParameterDescriptor baud_descriptor;
        baud_descriptor.description = "Serial baud rate (positive integer)";
        baud_descriptor.read_only = true;
        const auto baud = declare_parameter<int64_t>("baud", 115200, baud_descriptor);
        if (port.empty())
        {
            throw std::invalid_argument("port must not be empty");
        }
        if (baud <= 0 || baud > std::numeric_limits<int>::max())
        {
            throw std::invalid_argument("baud must be a positive integer within int range");
        }
        check_byte_order();

        link_ = std::make_unique<Eleven::serial_mcu>(port, static_cast<int>(baud));
        subscription_ = create_subscription<nav_msgs::msg::Odometry>(
            kOdomTopic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile(),
            [this](nav_msgs::msg::Odometry::ConstSharedPtr message)
            {
                PosePayload payload{};
                try
                {
                    payload = decode_pose(*message);
                }
                catch (const std::exception& error)
                {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                         "Skipping invalid odometry: %s", error.what());
                    return;
                }

                // float* 重载的 count 是 float 个数 3，不是字节数 12。
                // 底层在返回前复制数组；true 只表示入队，不保证已写入串口。
                if (!link_->serial_send(kPoseId, payload.data(), kPayloadFloatCount))
                {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                         "Failed to enqueue lidar pose (id=0x01)");
                    return;
                }
                RCLCPP_DEBUG(get_logger(), "Queued id=0x01 x=%.9g m y=%.9g m yaw=%.9g deg",
                             static_cast<double>(payload[0]), static_cast<double>(payload[1]),
                             static_cast<double>(payload[2]));
            });
        RCLCPP_INFO(get_logger(),
                    "Lidar serial link: topic=%s port=%s baud=%lld; "
                    "id=0x01 payload=[x(m), y(m), yaw(deg)] (3 float32, 12 bytes)",
                    subscription_->get_topic_name(), port.c_str(), static_cast<long long>(baud));
    }

private:
    // 成员逆序析构，先释放订阅，再释放串口及其收发线程。
    std::unique_ptr<Eleven::serial_mcu> link_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
};

}  // namespace

int main(int argc, char** argv)
{
    int exit_code = 0;
    try
    {
        rclcpp::init(argc, argv);
        const auto node = std::make_shared<SerialLidarLink>();
        rclcpp::spin(node);
    }
    catch (const std::exception& error)
    {
        RCLCPP_ERROR(rclcpp::get_logger("serial_lidar_link"), "%s", error.what());
        exit_code = 1;
    }
    if (rclcpp::ok())
    {
        rclcpp::shutdown();
    }
    return exit_code;
}
