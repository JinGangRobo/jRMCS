#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <string_view>

#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_utility/tick_timer.hpp>

#include "filter/low_pass_filter.hpp"
#include "hardware/device/can_packet.hpp"

namespace rmcs_core::hardware::device {

using rmcs_executor::Component;

/// @brief BuffCap (缓冲电容) CAN 驱动.
///
/// [RX] Chassis -> BuffCap (kCommandId, 8 字节)
///   字节 0-1: battery_power × 10 (大端 uint16), 范围 0 ~ 6553.5 W
///   字节 2-7: 保留 (填 0)
///
/// [TX] BuffCap -> Chassis (kStatusId, 8 字节, MSB-first 位流)
///   bit 0~11   remain_pct  0~100 %   ×10     0 ~ 1000
///   bit 12~23  vin         0~30 V    ×100    0 ~ 3000
///   bit 24~35  vcap        0~30 V    ×100    0 ~ 3000
///   bit 36~47  ccap        -80~80 A  ×20 +80 0 ~ 3200
///   bit 48~59  cin         -30~80 A  ×20 +30 0 ~ 2200
///   bit 60~63  保留 (0)
///
/// 注意: 12-bit 字段按发送顺序从高位到低位连续排列, 不能直接按小端整数取位.
/// 例如 vin 的 bit 12~23 分布在 byte1 低 4 位和 byte2 全部 8 位.
///
/// 典型用法:
/// @code
/// // 接收回调
/// if (buff_cap.match_then_store_status(data.can_id, data.can_data))
///     return;
///
/// // update()
/// buff_cap.update_status();
///
/// // command_update()
/// board_->start_transmit().can_transmit(
///     Spec::kCans.kCan1,
///     {.can_id = BuffCap::kCommandId, .can_data = buff_cap.generate_command().as_bytes()});
/// @endcode
class BuffCap {
public:
    static constexpr std::uint32_t kCommandId = 0x113; ///< Chassis -> BuffCap
    static constexpr std::uint32_t kStatusId = 0x114;  ///< BuffCap -> Chassis

    static constexpr double kMaxBatteryPower = 6553.5; ///< W, uint16 × 10

    /// @param status_component  注册输出接口的组件
    /// @param command_component 注册输入接口的组件
    /// @param interface_prefix  输出接口前缀, 默认 "/chassis/buff_cap"
    /// @param power_input_name  电池功率输入接口, 单位 W
    /// @param timeout_ticks     状态超时时间, 单位 update 周期 (默认 100 个周期)
    /// @param filter_cutoff_hz  状态低通滤波截止频率, 单位 Hz
    explicit BuffCap(
        Component& status_component, Component& command_component,
        std::string_view interface_prefix = "/chassis/buff_cap",
        std::string_view power_input_name = "/chassis/buff_cap/battery_power",
        unsigned int timeout_ticks = 100, double filter_cutoff_hz = 20.0)
        : timeout_ticks_(timeout_ticks)
        , remain_pct_filter_(filter_cutoff_hz, kFilterSamplingHz)
        , vin_filter_(filter_cutoff_hz, kFilterSamplingHz)
        , vcap_filter_(filter_cutoff_hz, kFilterSamplingHz)
        , ccap_filter_(filter_cutoff_hz, kFilterSamplingHz)
        , cin_filter_(filter_cutoff_hz, kFilterSamplingHz) {
        const std::string prefix{interface_prefix};

        status_component.register_output(
            prefix + "/remain_pct", remain_pct_, std::numeric_limits<double>::quiet_NaN());
        status_component.register_output(
            prefix + "/vin", vin_, std::numeric_limits<double>::quiet_NaN());
        status_component.register_output(
            prefix + "/vcap", vcap_, std::numeric_limits<double>::quiet_NaN());
        status_component.register_output(
            prefix + "/ccap", ccap_, std::numeric_limits<double>::quiet_NaN());
        status_component.register_output(
            prefix + "/cin", cin_, std::numeric_limits<double>::quiet_NaN());
        status_component.register_output(prefix + "/online", online_, false);

        command_component.register_input(std::string{power_input_name}, battery_power_, false);

        watchdog_.reset(timeout_ticks_);
    }

    /// @brief 在 CAN 接收回调中调用, 解析 BuffCap 的状态帧.
    /// @return 数据长度合法并成功写入时返回 true.
    bool store_status(std::span<const std::byte> can_data) {
        if (can_data.size() != 8) [[unlikely]]
            return false;

        can_data_.store(CanPacket8{can_data}, std::memory_order::relaxed);
        received_.store(true, std::memory_order::release);
        watchdog_.reset(timeout_ticks_);
        return true;
    }

    /// @brief CAN ID 匹配成功时解析状态帧.
    /// @return CAN ID 是否为 BuffCap 状态帧.
    bool match_then_store_status(std::uint32_t can_id, std::span<const std::byte> can_data) {
        if (can_id != kStatusId)
            return false;

        store_status(can_data);
        return true;
    }

    /// @brief 在组件 update() 中调用, 更新输出接口.
    void update_status() {
        if (watchdog_.tick()) {
            if (received_.load(std::memory_order::acquire) && *online_)
                RCLCPP_WARN(rclcpp::get_logger("HW_Diag"), "BuffCap offline!");
            *online_ = false;
            return;
        }

        if (!received_.load(std::memory_order::acquire)) {
            *online_ = false;
            return;
        }

        CanPacket8 packet = can_data_.load(std::memory_order::relaxed);
        const auto bytes = packet.as_bytes();

        const auto b0 = std::to_integer<std::uint8_t>(bytes[0]);
        const auto b1 = std::to_integer<std::uint8_t>(bytes[1]);
        const auto b2 = std::to_integer<std::uint8_t>(bytes[2]);
        const auto b3 = std::to_integer<std::uint8_t>(bytes[3]);
        const auto b4 = std::to_integer<std::uint8_t>(bytes[4]);
        const auto b5 = std::to_integer<std::uint8_t>(bytes[5]);
        const auto b6 = std::to_integer<std::uint8_t>(bytes[6]);
        const auto b7 = std::to_integer<std::uint8_t>(bytes[7]);

        const auto remain_raw = static_cast<std::uint16_t>((b0 << 4) | (b1 >> 4));
        const auto vin_raw = static_cast<std::uint16_t>(((b1 & 0x0F) << 8) | b2);
        const auto vcap_raw = static_cast<std::uint16_t>((b3 << 4) | (b4 >> 4));
        const auto ccap_raw = static_cast<std::uint16_t>(((b4 & 0x0F) << 8) | b5);
        const auto cin_raw = static_cast<std::uint16_t>((b6 << 4) | (b7 >> 4));

        *remain_pct_ = remain_pct_filter_.update(remain_raw / 10.0);
        *vin_ = vin_filter_.update(vin_raw / 100.0);
        *vcap_ = vcap_filter_.update(vcap_raw / 100.0);
        *ccap_ = ccap_filter_.update(ccap_raw / 20.0 - 80.0);
        *cin_ = cin_filter_.update(cin_raw / 20.0 - 30.0);
        *online_ = true;
    }

    /// @brief 生成发送给 BuffCap 的功率指令帧.
    ///        未绑定 /chassis/buff_cap/battery_power 时按 0 W 处理.
    CanPacket8 generate_command() const {
        return generate_command(battery_power_.ready() ? *battery_power_ : 0.0);
    }

    /// @brief 生成发送给 BuffCap 的功率指令帧.
    /// @param battery_power 期望从电池吸收的功率 (W), 超出 0~6553.5 会被截断.
    CanPacket8 generate_command(double battery_power) const {
        if (!std::isfinite(battery_power))
            battery_power = 0.0;
        battery_power = std::clamp(battery_power, 0.0, kMaxBatteryPower);

        const auto raw = static_cast<std::uint16_t>(std::lround(battery_power * 10.0));

        CanPacket8 packet{};
        auto bytes = packet.as_writable_bytes();
        for (auto& byte : bytes)
            byte = std::byte{0};

        // battery_power: 大端 uint16
        bytes[0] = static_cast<std::byte>(raw >> 8);
        bytes[1] = static_cast<std::byte>(raw & 0xFF);

        return packet;
    }

    double remain_pct() const { return *remain_pct_; }
    double vin() const { return *vin_; }
    double vcap() const { return *vcap_; }
    double ccap() const { return *ccap_; }
    double cin() const { return *cin_; }
    bool online() const { return *online_; }

private:
    static constexpr double kFilterSamplingHz = 1000.0;

    unsigned int timeout_ticks_;
    rmcs_utility::TickTimer watchdog_;

    filter::LowPassFilter<> remain_pct_filter_;
    filter::LowPassFilter<> vin_filter_;
    filter::LowPassFilter<> vcap_filter_;
    filter::LowPassFilter<> ccap_filter_;
    filter::LowPassFilter<> cin_filter_;

    // CAN 接收线程写, update 线程读.
    std::atomic<CanPacket8> can_data_{};
    static_assert(decltype(can_data_)::is_always_lock_free);
    std::atomic<bool> received_{false};
    static_assert(decltype(received_)::is_always_lock_free);

    Component::InputInterface<double> battery_power_;

    Component::OutputInterface<double> remain_pct_;
    Component::OutputInterface<double> vin_;
    Component::OutputInterface<double> vcap_;
    Component::OutputInterface<double> ccap_;
    Component::OutputInterface<double> cin_;
    Component::OutputInterface<bool> online_;
};

} // namespace rmcs_core::hardware::device
