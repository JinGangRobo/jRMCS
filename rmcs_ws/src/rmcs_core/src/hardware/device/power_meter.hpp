#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>
#include <string>

#include <atomic>

#include <rmcs_executor/component.hpp>
#include <rmcs_utility/package_receive.hpp>

namespace rmcs_core::hardware::device {
using rmcs_executor::Component;

/// @brief 下板 UART 上的 12 字节定长功率计.
///
/// 帧结构 (小端, 定长 12 字节, 与 Python struct '<Hhhh' 一致):
///   [0]      0xAA          帧头 1
///   [1]      0x55          帧头 2
///   [2]      0x46 ('F')    帧类型
///   [3..4]   uint16        电压, mV
///   [5..6]   int16         电流, mA
///   [7..8]   int16         功率, 0.01 W
///   [9..10]  int16         峰值功率, 0.01 W
///   [11]     uint8         校验和 = sum(frame[0..10]) & 0xFF
///
/// 注意: 原始脚本注释把功率/峰值功率写成无符号 H, 但实际解包格式为 '<Hhhh',
///       即电流/功率/峰值均为有符号 int16. 本驱动与脚本实际运行行为保持一致.
class PowerMeter {
public:
    static constexpr std::size_t package_length = 12;

    /// @param status_component 拥有这些输出接口的组件 (哪个组件注册就传哪个).
    /// @param prefix 输出名前缀, 默认 "/power_meter", 会注册:
    ///        <prefix>/voltage, <prefix>/current, <prefix>/power, <prefix>/peak_power.
    explicit PowerMeter(Component& status_component, const std::string& prefix = "/power_meter") {
        status_component.register_output(
            prefix + "/voltage", voltage_, std::numeric_limits<double>::quiet_NaN());
        status_component.register_output(
            prefix + "/current", current_, std::numeric_limits<double>::quiet_NaN());
        status_component.register_output(
            prefix + "/power", power_, std::numeric_limits<double>::quiet_NaN());
        status_component.register_output(
            prefix + "/peak_power", peak_power_, std::numeric_limits<double>::quiet_NaN());
    }

    /// @brief 在 UART 接收回调里调用, 可传入任意长度 (含半帧/多帧/错位) 的字节流.
    /// @return 本段数据里是否至少解析出一帧完整且校验通过的帧.
    bool store_status(const std::byte* uart_data, std::size_t uart_data_length) {
        struct Stream {
            const std::byte* data;
            std::size_t data_length;

            std::size_t read(std::byte* buffer, std::size_t size) {
                if (size > data_length)
                    size = data_length;

                std::memcpy(buffer, data, size);
                data += size;
                data_length -= size;
                return size;
            }
        } stream{uart_data, uart_data_length};

        bool success = false;
        while (stream.data_length)
            success |= store_status<std::byte>(stream);
        return success;
    }

    bool store_status(std::span<const std::byte> uart_data) {
        return store_status(uart_data.data(), uart_data.size());
    }

    /// @brief 在组件 update() 里调用, 把最近一帧写到输出接口.
    ///        收到第一帧之前输出保持 NaN, 便于下游判断"暂无数据".
    void update_status() {
        if (!received_.load(std::memory_order::acquire))
            return;

        const auto payload = payload_.load(std::memory_order::relaxed);

        *voltage_ = static_cast<double>(payload.voltage_mv) / 1000.0;
        *current_ = static_cast<double>(payload.current_ma) / 1000.0;
        *power_ = static_cast<double>(payload.power_centiwatt) / 100.0;
        *peak_power_ = static_cast<double>(payload.peak_power_centiwatt) / 100.0;
    }

    double get_voltage() const { return *voltage_; }
    double get_current() const { return *current_; }
    double get_power() const { return *power_; }
    double get_peak_power() const { return *peak_power_; }

private:
    struct __attribute__((packed)) Package {
        uint8_t header[2];
        uint8_t type;
        uint8_t voltage[2];
        uint8_t current[2];
        uint8_t power[2];
        uint8_t peak_power[2];
        uint8_t checksum;

        static constexpr uint8_t kHeader1 = 0xAA;
        static constexpr uint8_t kHeader2 = 0x55;
        static constexpr uint8_t kType = 0x46;

        bool header_valid() const {
            return header[0] == kHeader1 && header[1] == kHeader2 && type == kType;
        }

        uint16_t raw_voltage() const {
            return static_cast<uint16_t>(static_cast<uint16_t>(voltage[0]) | voltage[1] << 8);
        }
        int16_t raw_current() const {
            return static_cast<int16_t>(static_cast<uint16_t>(current[0]) | current[1] << 8);
        }
        int16_t raw_power() const {
            return static_cast<int16_t>(static_cast<uint16_t>(power[0]) | power[1] << 8);
        }
        int16_t raw_peak_power() const {
            return static_cast<int16_t>(static_cast<uint16_t>(peak_power[0]) | peak_power[1] << 8);
        }

        uint8_t calculate_checksum() const {
            const auto* bytes = reinterpret_cast<const uint8_t*>(this);
            uint16_t sum = 0;
            for (std::size_t i = 0; i < sizeof(Package) - 1; ++i)
                sum = static_cast<uint16_t>(sum + bytes[i]);
            return static_cast<uint8_t>(sum & 0xFF);
        }
    };
    static_assert(sizeof(Package) == package_length);

    /// 跨线程共享的最近一帧数据, 设计成 8 字节以保证 lock-free.
    struct __attribute__((packed)) Payload {
        uint16_t voltage_mv;
        int16_t current_ma;
        int16_t power_centiwatt;
        int16_t peak_power_centiwatt;
    };
    static_assert(sizeof(Payload) == 8);

    template <rmcs_utility::is_byte ByteT>
    bool store_status(rmcs_utility::is_readable_stream<ByteT> auto& stream) {
        const auto result = rmcs_utility::receive_package<3, ByteT>(
            stream, package_, cache_size_,
            [](const Package& package) { return package.header_valid(); },
            [](const Package& package) {
                return package.checksum == package.calculate_checksum();
            });

        if (result != rmcs_utility::ReceiveResult::SUCCESS)
            return false;

        cache_size_ = 0;
        payload_.store(
            Payload{
                .voltage_mv = package_.raw_voltage(),
                .current_ma = package_.raw_current(),
                .power_centiwatt = package_.raw_power(),
                .peak_power_centiwatt = package_.raw_peak_power(),
            },
            std::memory_order::relaxed);
        received_.store(true, std::memory_order::release);
        return true;
    }

    // 仅接收回调线程访问.
    Package package_{};
    std::size_t cache_size_ = 0;

    // 接收回调线程写, update 线程读.
    std::atomic<Payload> payload_{};
    static_assert(decltype(payload_)::is_always_lock_free);
    std::atomic<bool> received_{false};

    Component::OutputInterface<double> voltage_;
    Component::OutputInterface<double> current_;
    Component::OutputInterface<double> power_;
    Component::OutputInterface<double> peak_power_;
};

} // namespace rmcs_core::hardware::device
