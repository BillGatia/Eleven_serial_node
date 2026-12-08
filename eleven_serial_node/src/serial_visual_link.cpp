// 将视觉 JSON 话题转为串口帧；每条消息对应一帧，不缓存或重复发送历史结果。
#include <eleven_serial_node/serial_mcu.hpp>

#include <nlohmann/json.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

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

constexpr uint8_t kColorAreaId = 0x10;
constexpr uint8_t kAngleDegId = 0x11;
constexpr uint8_t kCenterYId = 0x12;
constexpr uint8_t kPayloadFloatCount = 3;
using VisualPayload = std::array<float, kPayloadFloatCount>;

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
              "The serial protocol requires IEEE-754 float32");
static_assert(sizeof(VisualPayload) == 12, "Visual payload must be 12 bytes");

// serial_mcu 直接复制 float 字节，不能在大端平台上静默发送错误编码。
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

VisualPayload decode_message(const std::string& text, const char* field)
{
    const auto message = nlohmann::json::parse(text);
    if (!message.is_object())
    {
        throw std::invalid_argument("JSON root must be an object");
    }

    const auto color = message.find("color");
    if (color == message.end() || !color->is_string())
    {
        throw std::invalid_argument("color must be BLUE or RED");
    }

    VisualPayload payload{0.0f, 0.0f, 0.0f};
    const auto& color_name = color->get_ref<const std::string&>();
    if (color_name == "RED")
    {
        payload[0] = 1.0f;
    }
    else if (color_name != "BLUE")
    {
        throw std::invalid_argument("color must be BLUE or RED");
    }

    const auto value = message.find(field);
    if (value == message.end())
    {
        throw std::invalid_argument(std::string("missing field: ") + field);
    }
    if (value->is_null())
    {
        return payload;  // [颜色, 无效, 0]；与有效的数值零区分。
    }
    if (!value->is_number())
    {
        throw std::invalid_argument(std::string(field) + " must be a number or null");
    }

    const double number = value->get<double>();
    const double float_max = static_cast<double>(std::numeric_limits<float>::max());
    if (!std::isfinite(number) || number < -float_max || number > float_max)
    {
        throw std::invalid_argument(std::string(field) + " is outside finite float32 range");
    }

    payload[1] = 1.0f;
    payload[2] = static_cast<float>(number);
    if (!std::isfinite(payload[2]))
    {
        throw std::invalid_argument(std::string(field) + " cannot be encoded as finite float32");
    }
    return payload;
}

class SerialVisualLink final : public rclcpp::Node
{
public:
    SerialVisualLink() : Node("serial_visual_link")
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
        colorarea_sub_ = subscribe("/camera/colorarea", kColorAreaId, "area_ratio");
        angledeg_sub_ = subscribe("/camera/angledeg", kAngleDegId, "angle_deg");
        centery_sub_ = subscribe("/camera/certeryvel", kCenterYId, "center_y_ratio");

        RCLCPP_INFO(get_logger(),
                    "Visual serial link: port=%s baud=%lld; IDs=0x10/0x11/0x12; "
                    "payload=[color, valid, value] (3 float32)",
                    port.c_str(), static_cast<long long>(baud));
    }

private:
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscribe(
        const char* topic, uint8_t id, const char* field)
    {
        // topic 和 field 由上方字符串字面量提供，生命周期覆盖订阅回调。
        return create_subscription<std_msgs::msg::String>(
            topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile(),
            [this, topic, id, field](std_msgs::msg::String::ConstSharedPtr message)
            {
                VisualPayload payload{};
                try
                {
                    payload = decode_message(message->data, field);
                }
                catch (const std::exception& error)
                {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                         "Skipping invalid message on %s: %s",
                                         topic, error.what());
                    return;
                }

                // 选择 float* 重载：最后一个参数是 float 个数 3，而不是字节数 12。
                // serial_send 在返回前复制载荷，局部数组可安全释放；true 仅表示入队。
                if (!link_->serial_send(id, payload.data(), kPayloadFloatCount))
                {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                         "Failed to enqueue visual frame: topic=%s id=0x%02X",
                                         topic, static_cast<unsigned>(id));
                    return;
                }
                RCLCPP_DEBUG(get_logger(),
                             "Queued id=0x%02X color=%.0f valid=%.0f value=%.9g",
                             static_cast<unsigned>(id), static_cast<double>(payload[0]),
                             static_cast<double>(payload[1]), static_cast<double>(payload[2]));
            });
    }

    // 成员逆序析构：先释放订阅，再释放串口及其工作线程。
    std::unique_ptr<Eleven::serial_mcu> link_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr colorarea_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr angledeg_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr centery_sub_;
};

}  // namespace

int main(int argc, char** argv)
{
    int exit_code = 0;
    try
    {
        rclcpp::init(argc, argv);
        // 单线程执行订阅回调；串口收发由 serial_mcu 内部线程处理。
        const auto node = std::make_shared<SerialVisualLink>();
        rclcpp::spin(node);
    }
    catch (const std::exception& error)
    {
        RCLCPP_ERROR(rclcpp::get_logger("serial_visual_link"), "%s", error.what());
        exit_code = 1;
    }
    if (rclcpp::ok())
    {
        rclcpp::shutdown();
    }
    return exit_code;
}
