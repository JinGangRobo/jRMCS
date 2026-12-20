#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <eigen3/Eigen/Geometry>
#include <librmcs/board/c_board.hpp>
#include <librmcs/board/rmcs_board_lite.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>

#include "hardware/device/bmi088_ekf.hpp"
#include "hardware/device/board_clock_lifter.hpp"
#include "hardware/device/can_packet.hpp"
#include "hardware/device/dji_motor.hpp"
#include "hardware/device/et08a.hpp"
#include "hardware/device/remote_control.hpp"

namespace rmcs_core::hardware {

class HeavyArmorChassis
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    HeavyArmorChassis()
        : Node{get_component_name(), rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , command_component_(create_partner_component<HeavyArmorChassisCommand>(
              get_component_name() + "_command", *this))
        , chassis_board_(
              *this, *command_component_, get_parameter("board_serial_chassis_board").as_string())
        , climber_board_(
              *this, *command_component_, get_parameter("board_serial_climber_board").as_string()) {
        create_partner_component<ChassisEnable>(get_component_name() + "_enable", get_logger());
    }

    ~HeavyArmorChassis() override = default;

    void update() override {
        chassis_board_.update();
        climber_board_.update();
    }

private:
    class ChassisEnable final : public rmcs_executor::Component {
    public:
        explicit ChassisEnable(const rclcpp::Logger& logger)
            : logger_(logger) {
            register_input("/remote/switch/sa", sa_);
            register_input("/remote/et08a/valid", remote_valid_);
            register_input("/chassis/feedback_only", feedback_only_);
            register_output("/chassis/enable_flag", enabled_, false);
        }

        void update() override {
            using Switch = rmcs_msgs::Switch;
            const auto sa = *sa_;
            const auto now = Clock::now();
            if (!*remote_valid_ || (last_down_ && now - *last_down_ > kTransitionTimeout))
                last_down_.reset();

            *enabled_ = !*feedback_only_ && *remote_valid_ && sa == Switch::UP
                     && (*enabled_ || last_down_.has_value());
            if (*remote_valid_ && sa == Switch::DOWN)
                last_down_ = now;
            else if (sa == Switch::UP)
                last_down_.reset();

            if (sa != previous_sa_ || *remote_valid_ != previous_valid_) {
                const char* position = !*remote_valid_    ? "UNKNOWN"
                                     : sa == Switch::UP   ? "UP"
                                     : sa == Switch::DOWN ? "DOWN"
                                                          : "TRANSITION";
                RCLCPP_INFO(
                    logger_, "ET08A SA=%s enabled=%d feedback_only=%d valid=%d", position,
                    static_cast<int>(*enabled_), static_cast<int>(*feedback_only_),
                    static_cast<int>(*remote_valid_));
            }
            previous_sa_ = sa;
            previous_valid_ = *remote_valid_;
        }

    private:
        using Clock = std::chrono::steady_clock;
        static constexpr auto kTransitionTimeout = std::chrono::milliseconds(200);
        const rclcpp::Logger logger_;
        InputInterface<rmcs_msgs::Switch> sa_;
        InputInterface<bool> feedback_only_, remote_valid_;
        OutputInterface<bool> enabled_;
        std::optional<Clock::time_point> last_down_;
        bool previous_valid_ = false;
        rmcs_msgs::Switch previous_sa_ = rmcs_msgs::Switch::UNKNOWN;
    };

    class HeavyArmorChassisCommand : public rmcs_executor::Component {
    public:
        explicit HeavyArmorChassisCommand(HeavyArmorChassis& heavy_armor_chassis)
            : heavy_armor_chassis_(heavy_armor_chassis) {
            register_input("/chassis/enable_flag", enabled_);
        }

        void update() override {
            heavy_armor_chassis_.chassis_board_.command_update(*enabled_);
            heavy_armor_chassis_.climber_board_.command_update(*enabled_);
        }

    private:
        HeavyArmorChassis& heavy_armor_chassis_;
        InputInterface<bool> enabled_;
    };
    std::shared_ptr<HeavyArmorChassisCommand> command_component_;

    class SteeringPhotogate {
    public:
        SteeringPhotogate(HeavyArmorChassis& chassis, const std::string& prefix) {
            chassis.register_output(prefix + "/photogate_high", high_, false);
            chassis.register_output(prefix + "/photogate_valid", valid_, false);
            chassis.register_output(prefix + "/photogate_sample", sample_, 0u);
        }

        void store_status(bool high) {
            const std::scoped_lock lock(mutex_);
            last_high_ = high;
            received_at_ = Clock::now();
            ++sample_count_;
        }

        void update_status() {
            const std::scoped_lock lock(mutex_);
            *high_ = last_high_;
            *sample_ = sample_count_;
            *valid_ = received_at_ && Clock::now() - *received_at_ < kTimeout;
        }

    private:
        using Clock = std::chrono::steady_clock;
        static constexpr auto kTimeout = std::chrono::milliseconds(20);
        std::mutex mutex_;
        std::optional<Clock::time_point> received_at_;
        bool last_high_ = false;
        std::uint32_t sample_count_ = 0;
        OutputInterface<bool> high_;
        OutputInterface<bool> valid_;
        OutputInterface<std::uint32_t> sample_;
    };

    class ChassisBoard final : public librmcs::board::CBoard::Callback {
        static constexpr double kSteerReductionRatio = 136.0 / 17.0;
        static constexpr double kWheelReductionRatio = 268.0 / 17.0;

    public:
        explicit ChassisBoard(
            HeavyArmorChassis& heavy_armor_chassis,
            HeavyArmorChassisCommand& heavy_armor_chassis_command, std::string_view board_serial)
            : imu_(read_imu_config(heavy_armor_chassis))
            , drive_tx_divider_(read_tx_divider(heavy_armor_chassis, "drive_can_tx_divider", 1))
            , chassis_left_front_steer(
                  heavy_armor_chassis, heavy_armor_chassis_command, "/chassis/left_front_steering",
                  device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 1}
                      .set_reduction_ratio(kSteerReductionRatio)
                      .enable_multi_turn_angle())
            , chassis_left_front_wheel(
                  heavy_armor_chassis, heavy_armor_chassis_command, "/chassis/left_front_wheel",
                  device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 2}.set_reduction_ratio(
                      kWheelReductionRatio))
            , chassis_left_back_steer(
                  heavy_armor_chassis, heavy_armor_chassis_command, "/chassis/left_back_steering",
                  device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 3}
                      .set_reduction_ratio(kSteerReductionRatio)
                      .enable_multi_turn_angle())
            , chassis_left_back_wheel(
                  heavy_armor_chassis, heavy_armor_chassis_command, "/chassis/left_back_wheel",
                  device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 4}
                      .set_reduction_ratio(kWheelReductionRatio)
                      .set_reversed())
            , chassis_right_front_steer(
                  heavy_armor_chassis, heavy_armor_chassis_command, "/chassis/right_front_steering",
                  device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 1}
                      .set_reduction_ratio(kSteerReductionRatio)
                      .enable_multi_turn_angle())
            , chassis_right_front_wheel(
                  heavy_armor_chassis, heavy_armor_chassis_command, "/chassis/right_front_wheel",
                  device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 2}
                      .set_reduction_ratio(kWheelReductionRatio)
                      .set_reversed())
            , chassis_right_back_steer(
                  heavy_armor_chassis, heavy_armor_chassis_command, "/chassis/right_back_steering",
                  device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 3}
                      .set_reduction_ratio(kSteerReductionRatio)
                      .enable_multi_turn_angle())
            , chassis_right_back_wheel(
                  heavy_armor_chassis, heavy_armor_chassis_command, "/chassis/right_back_wheel",
                  device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 4}
                      .set_reduction_ratio(kWheelReductionRatio)
                      .set_reversed())
            , chassis_left_front_photogate(heavy_armor_chassis, "/chassis/left_front_steering")
            , chassis_left_back_photogate(heavy_armor_chassis, "/chassis/left_back_steering")
            , chassis_right_front_photogate(heavy_armor_chassis, "/chassis/right_front_steering")
            , chassis_right_back_photogate(heavy_armor_chassis, "/chassis/right_back_steering")
            , et08a_(read_et08a_channels(heavy_armor_chassis))
            , remote_control_(heavy_armor_chassis) {
            remote_control_.register_et08a(&et08a_);
            heavy_armor_chassis.register_output(
                "/chassis/feedback_only", feedback_only_,
                heavy_armor_chassis.get_parameter_or("feedback_only", false));
            heavy_armor_chassis.register_output("/chassis/pitch_imu", chassis_pitch_imu_, 0.0);
            heavy_armor_chassis.register_output("/chassis/roll_imu", chassis_roll_imu_, 0.0);
            heavy_armor_chassis.register_output(
                "/chassis/roll/velocity_imu", chassis_roll_velocity_imu_, 0.0);
            heavy_armor_chassis.register_output(
                "/chassis/pitch/velocity_imu", chassis_pitch_velocity_imu_, 0.0);
            heavy_armor_chassis.register_output(
                "/chassis/yaw/velocity_imu", chassis_yaw_velocity_imu_, 0.0);

            board_ = std::make_unique<librmcs::board::CBoard>(*this, board_serial);

            board_->start_transmit()
                .gpio_digital_read(Spec::kGpios.kPwm3, {.period_ms = 1})
                .gpio_digital_read(Spec::kGpios.kPwm4, {.period_ms = 1})
                .gpio_digital_read(Spec::kGpios.kPwm5, {.period_ms = 1})
                .gpio_digital_read(Spec::kGpios.kPwm6, {.period_ms = 1});
        }

        ~ChassisBoard() final = default;

        void update() {
            if (const auto snapshot = imu_.snapshot()) {
                const auto& q = snapshot->orientation;
                const double sin_pitch =
                    std::clamp(2.0 * (q.w() * q.y() - q.z() * q.x()), -1.0, 1.0);
                // Positive pitch_imu = chassis nose pitched up (matches climber convention).
                *chassis_pitch_imu_ = -std::asin(sin_pitch);
                *chassis_roll_imu_ = std::atan2(
                    2.0 * (q.w() * q.x() + q.y() * q.z()),
                    1.0 - 2.0 * (q.x() * q.x() + q.y() * q.y()));
                *chassis_roll_velocity_imu_ = snapshot->gyro_body.x();
                *chassis_pitch_velocity_imu_ = snapshot->gyro_body.y();
                *chassis_yaw_velocity_imu_ = snapshot->gyro_body.z();
            }

            chassis_left_front_steer.update_status();
            chassis_left_front_wheel.update_status();
            chassis_left_back_steer.update_status();
            chassis_left_back_wheel.update_status();

            chassis_right_front_steer.update_status();
            chassis_right_front_wheel.update_status();
            chassis_right_back_steer.update_status();
            chassis_right_back_wheel.update_status();

            chassis_left_front_photogate.update_status();
            chassis_left_back_photogate.update_status();
            chassis_right_front_photogate.update_status();
            chassis_right_back_photogate.update_status();

            remote_control_.update();
        }

        void command_update(bool enabled) {
            if (*feedback_only_) {
                previous_enabled_ = false;
                return;
            }

            const bool disable_edge = previous_enabled_ && !enabled;
            previous_enabled_ = enabled;

            const std::uint64_t tick = tx_tick_++;
            const bool send_drive = disable_edge || (tick % drive_tx_divider_ == 0);
            if (!send_drive)
                return;

            device::CanPacket8 left_drive_packet{0};
            device::CanPacket8 right_drive_packet{0};
            if (enabled) {
                left_drive_packet = device::CanPacket8{
                    chassis_left_front_steer.generate_command(),
                    chassis_left_front_wheel.generate_command(),
                    chassis_left_back_steer.generate_command(),
                    chassis_left_back_wheel.generate_command()};
                right_drive_packet = device::CanPacket8{
                    chassis_right_front_steer.generate_command(),
                    chassis_right_front_wheel.generate_command(),
                    chassis_right_back_steer.generate_command(),
                    chassis_right_back_wheel.generate_command()};
            }

            board_->start_transmit()
                .can_transmit(
                    Spec::kCans.kCan1, {.can_id = 0x200, .can_data = left_drive_packet.as_bytes()})
                .can_transmit(
                    Spec::kCans.kCan2,
                    {.can_id = 0x200, .can_data = right_drive_packet.as_bytes()});
        }

    private:
        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (data.is_extended_can_id || data.is_remote_transmission) [[unlikely]]
                return;
            if (data.can_data.size() != 8) [[unlikely]]
                return;

            if (can == Spec::kCans.kCan1) {
                if (data.can_id == 0x201) {
                    chassis_left_front_steer.store_status(data.can_data);
                } else if (data.can_id == 0x202) {
                    chassis_left_front_wheel.store_status(data.can_data);
                } else if (data.can_id == 0x203) {
                    chassis_left_back_steer.store_status(data.can_data);
                } else if (data.can_id == 0x204) {
                    chassis_left_back_wheel.store_status(data.can_data);
                }
            } else if (can == Spec::kCans.kCan2) {
                if (data.can_id == 0x201) {
                    chassis_right_front_steer.store_status(data.can_data);
                } else if (data.can_id == 0x202) {
                    chassis_right_front_wheel.store_status(data.can_data);
                } else if (data.can_id == 0x203) {
                    chassis_right_back_steer.store_status(data.can_data);
                } else if (data.can_id == 0x204) {
                    chassis_right_back_wheel.store_status(data.can_data);
                }
            }
        }

        void gpio_digital_read_result_callback(
            const Spec::Gpio& gpio, const View::GpioDigital& data) override {
            if (gpio == Spec::kGpios.kPwm3) {
                chassis_left_front_photogate.store_status(data.high);
            } else if (gpio == Spec::kGpios.kPwm4) {
                chassis_left_back_photogate.store_status(data.high);
            } else if (gpio == Spec::kGpios.kPwm5) {
                chassis_right_front_photogate.store_status(data.high);
            } else if (gpio == Spec::kGpios.kPwm6) {
                chassis_right_back_photogate.store_status(data.high);
            }
        }

        void uart_receive_callback(const Spec::Uart& uart, const View::Uart& data) override {
            if (uart == Spec::kUarts.kDbus) {
                et08a_.store_status(data.uart_data, data.idle_delimited);
            }
        }

        static std::uint64_t read_tx_divider(
            const HeavyArmorChassis& heavy_armor_chassis, const std::string& name,
            std::int64_t default_value) {
            const auto divider = heavy_armor_chassis.get_parameter_or(name, default_value);
            if (divider < 1 || divider > 20)
                throw std::invalid_argument(name + " must be in [1, 20] (50 Hz .. 1000 Hz)");
            return static_cast<std::uint64_t>(divider);
        }

        static device::Bmi088Ekf::Config
            read_imu_config(const HeavyArmorChassis& heavy_armor_chassis) {
            const auto rpy_deg = heavy_armor_chassis.get_parameter_or(
                "imu_mount_rpy_deg", std::vector<double>{0.0, 0.0, 0.0});
            if (rpy_deg.size() != 3 || !std::isfinite(rpy_deg[0]) || !std::isfinite(rpy_deg[1])
                || !std::isfinite(rpy_deg[2])) {
                throw std::invalid_argument("imu_mount_rpy_deg must have 3 finite values [r,p,y]");
            }
            constexpr double kDegToRad = std::numbers::pi / 180.0;
            const Eigen::Matrix3d rotation =
                (Eigen::AngleAxisd(rpy_deg[2] * kDegToRad, Eigen::Vector3d::UnitZ())
                 * Eigen::AngleAxisd(rpy_deg[1] * kDegToRad, Eigen::Vector3d::UnitY())
                 * Eigen::AngleAxisd(rpy_deg[0] * kDegToRad, Eigen::Vector3d::UnitX()))
                    .toRotationMatrix();
            // body_to_sensor maps body frame vectors into sensor frame (Bmi088Ekf applies
            // transpose).
            return device::Bmi088Ekf::Config{.body_to_sensor = rotation.transpose()};
        }

        static std::vector<std::int64_t>
            read_et08a_channels(const HeavyArmorChassis& heavy_armor_chassis) {
            const auto& defaults = device::Et08a::kDefaultChannels;
            return heavy_armor_chassis.get_parameter_or(
                "et08a_channels", std::vector<std::int64_t>(defaults.begin(), defaults.end()));
        }

        void accelerometer_receive_callback(const View::ImuAccelerometer& data) override {
            const auto timestamp = board_clock_lifter_.advance_timebase(data.timestamp_quarter_us);
            imu_.push_accelerometer_sample(data.x, data.y, data.z, timestamp);
        }

        void gyroscope_receive_callback(const View::ImuGyroscope& data) override {
            const auto timestamp = board_clock_lifter_.lift_timestamp(data.timestamp_quarter_us);
            if (!timestamp.has_value())
                return;
            imu_.try_update_with_gyroscope_sample(data.x, data.y, data.z, *timestamp);
        }

        OutputInterface<bool> feedback_only_;
        device::Bmi088Ekf imu_;
        device::BoardClockLifter board_clock_lifter_;
        const std::uint64_t drive_tx_divider_;
        std::uint64_t tx_tick_ = 0;
        bool previous_enabled_ = false;

        OutputInterface<double> chassis_pitch_imu_;
        OutputInterface<double> chassis_roll_imu_;
        OutputInterface<double> chassis_roll_velocity_imu_;
        OutputInterface<double> chassis_pitch_velocity_imu_;
        OutputInterface<double> chassis_yaw_velocity_imu_;

        device::DjiMotor chassis_left_front_steer;
        device::DjiMotor chassis_left_front_wheel;
        device::DjiMotor chassis_left_back_steer;
        device::DjiMotor chassis_left_back_wheel;

        device::DjiMotor chassis_right_front_steer;
        device::DjiMotor chassis_right_front_wheel;
        device::DjiMotor chassis_right_back_steer;
        device::DjiMotor chassis_right_back_wheel;

        SteeringPhotogate chassis_left_front_photogate;
        SteeringPhotogate chassis_left_back_photogate;
        SteeringPhotogate chassis_right_front_photogate;
        SteeringPhotogate chassis_right_back_photogate;

        device::Et08a et08a_;
        device::RemoteControl remote_control_;

        std::unique_ptr<librmcs::board::CBoard> board_;
    };

    class ClimberBoard final : public librmcs::board::RmcsBoardLite::Callback {
    public:
        explicit ClimberBoard(
            HeavyArmorChassis& heavy_armor_chassis,
            HeavyArmorChassisCommand& heavy_armor_chassis_command, std::string_view board_serial)
            : feedback_only_(heavy_armor_chassis.get_parameter_or("feedback_only", false))
            , climber_left_track(
                  heavy_armor_chassis, heavy_armor_chassis_command, "/chassis/climber/left_track",
                  device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 5}
                      .enable_multi_turn_angle().set_reversed())
            , climber_left_rear_leg(
                  heavy_armor_chassis, heavy_armor_chassis_command,
                  "/chassis/climber/left_rear_leg",
                  device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 6}
                      .enable_multi_turn_angle())
            , climber_right_track(
                  heavy_armor_chassis, heavy_armor_chassis_command, "/chassis/climber/right_track",
                  device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 5}
                      .enable_multi_turn_angle())
            , climber_right_rear_leg(
                  heavy_armor_chassis, heavy_armor_chassis_command,
                  "/chassis/climber/right_rear_leg",
                  device::DjiMotor::Config{device::DjiMotor::Type::kM3508, 6}
                      .enable_multi_turn_angle()) {
            board_ = std::make_unique<librmcs::board::RmcsBoardLite>(*this, board_serial);
        }

        ~ClimberBoard() final = default;

        void update() {
            climber_left_track.update_status();
            climber_left_rear_leg.update_status();
            climber_right_track.update_status();
            climber_right_rear_leg.update_status();
        }

        void command_update(bool enabled) {
            if (feedback_only_)
                return;

            device::CanPacket8 left_climber_packet{0};
            device::CanPacket8 right_climber_packet{0};
            if (enabled) {
                left_climber_packet = device::CanPacket8{
                    climber_left_track.generate_command(), climber_left_rear_leg.generate_command(),
                    device::CanPacket8::PaddingQuarter{}, device::CanPacket8::PaddingQuarter{}};
                right_climber_packet = device::CanPacket8{
                    climber_right_track.generate_command(),
                    climber_right_rear_leg.generate_command(), device::CanPacket8::PaddingQuarter{},
                    device::CanPacket8::PaddingQuarter{}};
            }

            // Left climber (track ID5, rear_leg ID6) on CAN3; right climber on CAN2.
            board_->start_transmit()
                .can_transmit(
                    Spec::kCans.kCan3,
                    {.can_id = 0x1ff, .can_data = left_climber_packet.as_bytes()})
                .can_transmit(
                    Spec::kCans.kCan2,
                    {.can_id = 0x1ff, .can_data = right_climber_packet.as_bytes()});
        }

    private:
        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (data.is_extended_can_id || data.is_remote_transmission) [[unlikely]]
                return;
            if (data.can_data.size() != 8) [[unlikely]]
                return;

            if (can == Spec::kCans.kCan3) {
                if (data.can_id == 0x205) {
                    climber_left_track.store_status(data.can_data);
                } else if (data.can_id == 0x206) {
                    climber_left_rear_leg.store_status(data.can_data);
                }
            } else if (can == Spec::kCans.kCan2) {
                if (data.can_id == 0x205) {
                    climber_right_track.store_status(data.can_data);
                } else if (data.can_id == 0x206) {
                    climber_right_rear_leg.store_status(data.can_data);
                }
            }
        }

        const bool feedback_only_;
        device::DjiMotor climber_left_track;
        device::DjiMotor climber_left_rear_leg;
        device::DjiMotor climber_right_track;
        device::DjiMotor climber_right_rear_leg;

        std::unique_ptr<librmcs::board::RmcsBoardLite> board_;
    };

    ChassisBoard chassis_board_;
    ClimberBoard climber_board_;
};

} // namespace rmcs_core::hardware

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::HeavyArmorChassis, rmcs_executor::Component)
