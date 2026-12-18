// 缓存红蓝两色的最新视觉数据，按固定频率合并为 ID 0x13 的一帧。
#include <eleven_serial_node/serial_mcu.hpp>

#include <nlohmann/json.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <array>
#include <cmath>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

namespace
{

constexpr uint8_t kFrameId = 0x13;
constexpr uint8_t kPayloadFloatCount = 14;
constexpr std::size_t kColorCount = 2;
constexpr std::size_t kMetricCount = 3;
constexpr std::size_t kFloatsPerColor = 7;
enum class Metric : std::size_t { Area = 0, Angle = 1, CenterY = 2 };
using VisualPayload = std::array<float, kPayloadFloatCount>;
// 复用原节点解析格式：[颜色、有效标志、数值]，仅用于更新缓存。
using DecodedValue = std::array<float, 3>;
using SteadyClock = std::chrono::steady_clock;

struct CachedValue
{
    float value = 0.0f;
    bool valid = false;
    bool received = false;
    SteadyClock::time_point received_at{};
};

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
              "The serial protocol requires IEEE-754 float32");
static_assert(sizeof(VisualPayload) == 56, "Visual payload must be 56 bytes");
static_assert(sizeof(VisualPayload) <= MAX_PAYLOAD_LEN, "Payload exceeds protocol limit");
static_assert(kColorCount * kFloatsPerColor == kPayloadFloatCount,
              "Color layout must fill the payload");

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

DecodedValue decode_message(const std::string& text, const char* field)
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

    DecodedValue payload{0.0f, 0.0f, 0.0f};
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

// 转为整数纳秒前先检查范围，避免极端频率造成零周期或整数溢出。
std::chrono::nanoseconds make_send_period(double send_hz)
{
    if (!std::isfinite(send_hz) || send_hz <= 0.0)
    {
        throw std::invalid_argument("send_hz must be finite and positive");
    }
    const long double period_ns = 1000000000.0L / static_cast<long double>(send_hz);
    using Rep = std::chrono::nanoseconds::rep;
    const long double max_ns = static_cast<long double>(std::numeric_limits<Rep>::max());
    // 使用严格上界，兼容 long double 精度不足以精确表示整数上限的平台。
    if (!std::isfinite(period_ns) || period_ns < 1.0L || period_ns >= max_ns)
    {
        throw std::invalid_argument("send_hz produces a zero or overflowing timer period");
    }
    return std::chrono::nanoseconds(static_cast<Rep>(period_ns));
}

class SerialVisualLink02 final : public rclcpp::Node
{
public:
    SerialVisualLink02() : Node("serial_visual_link_02")
    {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        descriptor.description = "Serial device path";
        const auto port = declare_parameter<std::string>("port", "/dev/ttyUSB0", descriptor);
        descriptor.description = "Serial baud rate (positive integer)";
        const auto baud = declare_parameter<int64_t>("baud", 115200, descriptor);
        descriptor.description = "Combined frame send frequency in Hz (finite and positive)";
        const auto send_hz = declare_parameter<double>("send_hz", 30.0, descriptor);
        descriptor.description = "Per-metric timeout in seconds (finite and positive)";
        data_timeout_sec_ = declare_parameter<double>("data_timeout_sec", 0.5, descriptor);

        if (port.empty())
        {
            throw std::invalid_argument("port must not be empty");
        }
        if (baud <= 0 || baud > std::numeric_limits<int>::max())
        {
            throw std::invalid_argument("baud must be a positive integer within int range");
        }
        const auto send_period = make_send_period(send_hz);
        if (!std::isfinite(data_timeout_sec_) || data_timeout_sec_ <= 0.0)
        {
            throw std::invalid_argument("data_timeout_sec must be finite and positive");
        }
        check_byte_order();

        link_ = std::make_unique<Eleven::serial_mcu>(port, static_cast<int>(baud));
        colorarea_sub_ = subscribe("/camera/colorarea", Metric::Area, "area_ratio");
        angledeg_sub_ = subscribe("/camera/angledeg", Metric::Angle, "angle_deg");
        centery_sub_ = subscribe("/camera/certeryvel", Metric::CenterY, "center_y_ratio");
        // 所有回调使用默认互斥回调组，并由 main 的单线程执行器执行。
        send_timer_ = create_wall_timer(send_period, [this] { send_snapshot(); });

        RCLCPP_INFO(get_logger(),
                    "Combined visual link: port=%s baud=%lld id=0x13 "
                    "send_hz=%.9g timeout=%.9g s; BLUE then RED, 14 float32",
                    port.c_str(), static_cast<long long>(baud), send_hz, data_timeout_sec_);
    }

private:
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscribe(
        const char* topic, Metric metric, const char* field)
    {
        // topic 和 field 来自字符串字面量，覆盖订阅回调的生命周期。
        return create_subscription<std_msgs::msg::String>(
            topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile(),
            [this, topic, metric, field](std_msgs::msg::String::ConstSharedPtr message)
            {
                DecodedValue decoded{};
                try
                {
                    decoded = decode_message(message->data, field);
                }
                catch (const std::exception& error)
                {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                         "Skipping invalid message on %s: %s",
                                         topic, error.what());
                    return;  // 不覆盖旧值，也不延长旧值有效期。
                }

                const std::size_t color = decoded[0] == 0.0f ? 0 : 1;
                auto& cached = cache_[color][static_cast<std::size_t>(metric)];
                cached.value = decoded[2];
                cached.valid = decoded[1] == 1.0f;
                cached.received = true;
                cached.received_at = SteadyClock::now();
                // 包括 null 在内的合法消息均刷新时间；null 立即置为无效。
            });
    }

    void send_snapshot()
    {
        VisualPayload payload{};  // 无效和未收到项默认发送 valid=0、value=0。
        const auto now = SteadyClock::now();
        for (std::size_t color = 0; color < kColorCount; ++color)
        {
            const std::size_t base = color * kFloatsPerColor;
            payload[base] = static_cast<float>(color);
            for (std::size_t metric = 0; metric < kMetricCount; ++metric)
            {
                const auto& cached = cache_[color][metric];
                if (!cached.received || !cached.valid)
                {
                    continue;
                }
                const auto age = std::chrono::duration<double>(now - cached.received_at).count();
                if (age > data_timeout_sec_)
                {
                    continue;  // 只使这一项无效，其他项仍独立判断并发送。
                }
                payload[base + 1 + metric] = 1.0f;
                payload[base + 4 + metric] = cached.value;
            }
        }

        // float* 重载的长度单位是 float 个数：14，而不是字节数 56。
        // 底层同步复制到发送队列；返回 true 只表示入队，不表示已写到串口。
        if (!link_->serial_send(kFrameId, payload.data(), kPayloadFloatCount))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Failed to enqueue combined visual frame id=0x13");
            return;
        }
        RCLCPP_INFO(get_logger(),
                     "TX BLUE color=%.0f valid(area,angle,center_y)=[%.0f,%.0f,%.0f] value(area,angle,center_y)=[%.9g,%.9g,%.9g] "
                     "RED color=%.0f valid(area,angle,center_y)=[%.0f,%.0f,%.0f] value(area,angle,center_y)=[%.9g,%.9g,%.9g]",
                     static_cast<double>(payload[0]),
                     static_cast<double>(payload[1]), static_cast<double>(payload[2]),
                     static_cast<double>(payload[3]), static_cast<double>(payload[4]),
                     static_cast<double>(payload[5]), static_cast<double>(payload[6]),
                     static_cast<double>(payload[7]),
                     static_cast<double>(payload[8]), static_cast<double>(payload[9]),
                     static_cast<double>(payload[10]), static_cast<double>(payload[11]),
                     static_cast<double>(payload[12]), static_cast<double>(payload[13]));
    }

    std::array<std::array<CachedValue, kMetricCount>, kColorCount> cache_{};
    double data_timeout_sec_ = 0.5;
    // 逆序析构：先销毁定时器和订阅，再关闭串口线程，最后释放缓存。
    std::unique_ptr<Eleven::serial_mcu> link_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr colorarea_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr angledeg_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr centery_sub_;
    rclcpp::TimerBase::SharedPtr send_timer_;
};

}  // namespace

int main(int argc, char** argv)
{
    int exit_code = 0;
    try
    {
        rclcpp::init(argc, argv);
        // 单线程串行执行订阅和定时回调；串口收发由底层工作线程处理。
        const auto node = std::make_shared<SerialVisualLink02>();
        rclcpp::spin(node);
    }
    catch (const std::exception& error)
    {
        RCLCPP_ERROR(rclcpp::get_logger("serial_visual_link_02"), "%s", error.what());
        exit_code = 1;
    }
    if (rclcpp::ok())
    {
        rclcpp::shutdown();
    }
    return exit_code;
}
