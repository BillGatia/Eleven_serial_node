// FASTLIO2 当前帧实时转底盘中心位移：[x(m), y(m), yaw(deg)]。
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

// 零航向时，从底盘中心指向 LIO 定位参考点的偏移，按串口 X/Y 轴表示，单位米。
// 若从零航向原地转 180° 标定，先将两项设为 0，再填入 -ΔTX_X/2、-ΔTX_Y/2。
//constexpr double kForwardOffsetM = 0.254;  // 串口 X 轴上的偏移。
//constexpr double kLeftOffsetM = -0.297;      // 串口 Y 轴上的偏移。
constexpr double kForwardOffsetM = 0.25;  // 串口 X 轴上的偏移。
constexpr double kLeftOffsetM = -0.25;      // 串口 Y 轴上的偏移。
double MY_OFFSET_X = 0.00;
double MY_OFFSET_Y = 0.00;
// 串口位置保持 X 不变、Y 取反。镜像改变位置平面内的旋转正方向。
constexpr double kPositionYSign = 1.0;
// 下位机的航向正方向单独定义，保持已实测正确的发送约定。
constexpr double kTxYawSign = 1.0;

constexpr uint8_t kPoseId = 0x01;
constexpr uint8_t kPayloadFloatCount = 3;
constexpr char kOdomTopic[] = "/localizer/corrected_odom";
//constexpr char kOdomTopic[] = "/fastlio2/lio_odom";
constexpr double kPi = 3.14159265358979323846;
constexpr double kRadiansToDegrees = 180.0 / kPi;
using PosePayload = std::array<float, kPayloadFloatCount>;

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
              "The serial protocol requires IEEE-754 float32");
static_assert(sizeof(PosePayload) == 12, "Pose payload must be 12 bytes");
static_assert(kTxYawSign == -1.0 || kTxYawSign == 1.0, "TX yaw sign must be -1 or +1");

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
    if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y))
    {
        throw std::invalid_argument("input x/y must be finite");
    }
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
    double raw_yaw = 0.0;
    tf2::Matrix3x3(rotation).getRPY(roll, pitch, raw_yaw);
    // 在串口 X/Y 平面内旋转安装偏移：镜像 Y 后，R(yaw) 变成 R(-yaw)。
    const double compensation_yaw = kPositionYSign * raw_yaw;
    const double sin_yaw = std::sin(compensation_yaw);
    const double one_minus_cos_yaw = 1.0 - std::cos(compensation_yaw);
    const double one_plus_cos_yaw = 1.0 + std::cos(compensation_yaw);

    // p_center = (raw_x, -raw_y) + offset - R(compensation_yaw) * offset。
    // offset 为零航向下的安装几何基准，LIO 的 x/y/yaw 全零时输出自然全零。
    // 每帧独立计算，手动置零后的第一帧直接使用同一公式。
    double x = pose.position.x  + kForwardOffsetM * one_minus_cos_yaw + kLeftOffsetM * sin_yaw;
    double y = kPositionYSign * pose.position.y + kLeftOffsetM * one_minus_cos_yaw - kForwardOffsetM * sin_yaw;
    const double yaw_deg = std::remainder(kTxYawSign * raw_yaw, 2.0 * kPi) * kRadiansToDegrees;
    //暴力补偿
    if(yaw_deg < -10)
    {
        x += MY_OFFSET_X;
        y += MY_OFFSET_Y;
    }
    // float32 舍入也可能把接近 +180 的角度变成 +180，统一映射到 -180。
    float encoded_yaw = checked_float(yaw_deg);
    if (encoded_yaw >= 180.0f)
    {
        encoded_yaw = -180.0f;
    }
    return {checked_float(x), checked_float(y), encoded_yaw};
}

class SerialLidarLink02 final : public rclcpp::Node
{
public:
    SerialLidarLink02() : Node("serial_lidar_link_02")
    {
        if (!std::isfinite(kForwardOffsetM) || !std::isfinite(kLeftOffsetM))
        {
            throw std::invalid_argument("installation offsets must be finite");
        }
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
                                         "Failed to enqueue chassis pose (id=0x01)");
                    return;
                }
                RCLCPP_INFO(get_logger(), "TX x=%.2f m y=%.2f m yaw=%.2f deg",
                             static_cast<double>(payload[0]), static_cast<double>(payload[1]),
                             static_cast<double>(payload[2]));
            });
        RCLCPP_INFO(get_logger(),
                    "Chassis serial link: topic=%s port=%s baud=%lld; "
                    "id=0x01 payload=[x(m), y(m), yaw(deg)] (3 float32, 12 bytes); "
                    "forward_offset=%.6g m left_offset=%.6g m tx_yaw_sign=%.0f compensation_yaw_sign=%.0f",
                    subscription_->get_topic_name(), port.c_str(), static_cast<long long>(baud),
                    kForwardOffsetM, kLeftOffsetM, kTxYawSign, kPositionYSign);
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
        const auto node = std::make_shared<SerialLidarLink02>();
        rclcpp::spin(node);
    }
    catch (const std::exception& error)
    {
        RCLCPP_ERROR(rclcpp::get_logger("serial_lidar_link_02"), "%s", error.what());
        exit_code = 1;
    }
    if (rclcpp::ok())
    {
        rclcpp::shutdown();
    }
    return exit_code;
}
