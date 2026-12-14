// 云台 + 摩擦轮 + 拨弹板（板 A）
//
// 设备：
//   yaw      : DM4310，CAN2，0x2 / 0x52
//   pitch    : DM4310，CAN2，0x3 / 0x53
//   feeder   : DM4310，CAN2，0x1 / 0x51
//   friction : 3× M3508，CAN1，ID 1~3，命令 0x200，反馈 0x201~0x203
//   ET08A    : RF206S 接收机（DBUS，接在本板）
//
// 方向写死在硬件层：
//   yaw      不反
//   pitch    反
//   friction 1/2/3 反
//   feeder   不反
//
// 参数（heavy_gimbal_hardware 段）：
//   board_serial
//   yaw_zero_point / pitch_zero_point
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <utility>

#include <librmcs/board/c_board.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <std_msgs/msg/int32.hpp>

#include "hardware/device/can_packet.hpp"
#include "hardware/device/dji_motor.hpp"
#include "hardware/device/dm_motor.hpp"
#include "hardware/device/et08a.hpp"
#include "hardware/device/remote_control.hpp"

namespace rmcs_core::hardware {

class HeavyGimbal
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    HeavyGimbal()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , command_component_(
              create_partner_component<HeavyGimbalCommand>(get_component_name() + "_command", *this)) {

        command_divider_ = get_parameter_or("command_divider", 2);

        remote_control_ = std::make_unique<device::RemoteControl>(*this);
        board_ = std::make_unique<Board>(
            *this, *command_component_, get_parameter("board_serial").as_string());

        gimbal_calibrate_subscription_ = create_subscription<std_msgs::msg::Int32>(
            "/gimbal/calibrate", rclcpp::QoS{0},
            [this](std_msgs::msg::Int32::UniquePtr&&) {
                if (!board_)
                    return;
                const auto [yaw_zero, pitch_zero] = board_->calibrate_gimbal();
                RCLCPP_INFO(
                    get_logger(),
                    "[gimbal calibration] yaw_zero_point=%d pitch_zero_point=%d",
                    yaw_zero, pitch_zero);
            });
    }

    ~HeavyGimbal() final = default;

    void update() override {
        board_->update();
        remote_control_->update();
    }

    void command_update() {
        // CBoard 上行/下发缓冲区有限：CAN 指令降频发送，控制环仍是 1 kHz。
        if (command_divider_ > 1 && (command_counter_++ % command_divider_) != 0)
            return;
        board_->command_update();
    }

private:
    class HeavyGimbalCommand : public rmcs_executor::Component {
    public:
        explicit HeavyGimbalCommand(HeavyGimbal& robot)
            : robot_(robot) {}

        void update() override { robot_.command_update(); }

        HeavyGimbal& robot_;
    };
    std::shared_ptr<HeavyGimbalCommand> command_component_;

    class Board final : public librmcs::board::CBoard::Callback {
    public:
        friend class HeavyGimbal;

        explicit Board(
            HeavyGimbal& robot, HeavyGimbalCommand& command, std::string_view board_serial = {})
            : yaw_(robot, command, "/gimbal/yaw")
            , pitch_(robot, command, "/gimbal/pitch")
            , feeder_(robot, command, "/gimbal/bullet_feeder")
            , friction_(
                  {robot, command, "/gimbal/first_friction"},
                  {robot, command, "/gimbal/second_friction"},
                  {robot, command, "/gimbal/third_friction"}) {

            yaw_.configure(
                device::DmMotor::Config{device::DmMotor::Type::kJ4310}
                    .set_reduction_ratio(48.0/90.0)
                    .set_encoder_zero_point(
                        static_cast<int>(robot.get_parameter_or("yaw_zero_point", 0)))
                    .enable_multi_turn_angle());

            pitch_.configure(
                device::DmMotor::Config{device::DmMotor::Type::kJ4310}
                    .set_encoder_zero_point(
                        static_cast<int>(robot.get_parameter_or("pitch_zero_point", 0)))
                    .enable_multi_turn_angle());

            feeder_.configure(
                device::DmMotor::Config{device::DmMotor::Type::kJ4310}
                    .enable_multi_turn_angle());

            friction_[0].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 1}
                    .set_reduction_ratio(1.0)
                    .set_reversed());
            friction_[1].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 2}
                    .set_reduction_ratio(1.0)
                    .set_reversed());
            friction_[2].configure(
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 3}
                    .set_reduction_ratio(1.0)
                    .set_reversed());

            robot.remote_control_->register_et08a(&et08a_);

            board_ = std::make_unique<librmcs::board::CBoard>(*this, board_serial);
        }

        ~Board() final = default;

        void update() {
            yaw_.update_status();
            pitch_.update_status();
            feeder_.update_status();
            for (auto& motor : friction_)
                motor.update_status();
        }

        void command_update() {
            auto friction_packet = device::CanPacket8{
                friction_[0].generate_command(), friction_[1].generate_command(),
                friction_[2].generate_command(), device::CanPacket8::PaddingQuarter{}};
            auto yaw_packet = yaw_.generate_torque_command();
            auto pitch_packet = pitch_.generate_torque_command();
            auto feeder_packet = feeder_.generate_torque_command();

            board_->start_transmit()
                .can_transmit(
                    Spec::kCans.kCan1,
                    {.can_id = 0x200, .can_data = friction_packet.as_bytes()})
                .can_transmit(
                    Spec::kCans.kCan2,
                    {.can_id = 0x2, .can_data = yaw_packet.as_bytes()})
                .can_transmit(
                    Spec::kCans.kCan2,
                    {.can_id = 0x3, .can_data = pitch_packet.as_bytes()})
                .can_transmit(
                    Spec::kCans.kCan2,
                    {.can_id = 0x1, .can_data = feeder_packet.as_bytes()});
        }

        std::pair<int, int> calibrate_gimbal() {
            return {yaw_.calibrate_zero_point(), pitch_.calibrate_zero_point()};
        }

    private:
        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (data.is_extended_can_id || data.is_remote_transmission) [[unlikely]]
                return;

            const auto can_id = data.can_id;
            bool matched = false;
            if (can == Spec::kCans.kCan1) {
                for (auto& motor : friction_)
                    if (motor.match_then_store_status(can_id, data.can_data)) {
                        matched = true;
                        break;
                    }
            } else if (can == Spec::kCans.kCan2) {
                if (can_id == 0x51) {
                    feeder_.store_status(data.can_data);
                    matched = true;
                } else if (can_id == 0x52) {
                    yaw_.store_status(data.can_data);
                    matched = true;
                } else if (can_id == 0x53) {
                    pitch_.store_status(data.can_data);
                    matched = true;
                }
            }

            // 调试：如果一直没日志，说明 CBoard 完全没收到 CAN；
            // 如果有日志但 ID 不对，说明电机 ID 和代码不一致。
            if (!matched && (++unknown_can_count_ % 1000 == 1)) {
                RCLCPP_INFO(
                    rclcpp::get_logger("HeavyGimbalCAN"), "CAN%s unknown id 0x%X",
                    can == Spec::kCans.kCan1 ? "1" : "2", can_id);
            }
        }

        void uart_receive_callback(const Spec::Uart& uart, const View::Uart& data) override {
            if (uart == Spec::kUarts.kDbus) {
                et08a_.store_status(data.uart_data, data.idle_delimited);
            }
        }

        device::Et08a et08a_;
        device::DmMotor yaw_;
        device::DmMotor pitch_;
        device::DmMotor feeder_;
        device::DjiMotor friction_[3];

        int unknown_can_count_ = 0;
        std::unique_ptr<librmcs::board::CBoard> board_;
    };

    std::unique_ptr<device::RemoteControl> remote_control_;
    std::unique_ptr<Board> board_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr gimbal_calibrate_subscription_;

    int command_divider_ = 2;
    int command_counter_ = 0;
};

} // namespace rmcs_core::hardware

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::HeavyGimbal, rmcs_executor::Component)
