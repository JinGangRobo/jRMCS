#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <eigen3/Eigen/Dense>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_core::controller::chassis {

// Translates ET08A joystick inputs (DR16-compatible axis convention) and SA
// enable gate into standard RMCS `/chassis/control_velocity` (BaseLink:
// +X forward, +Y left, +Z CCW yaw).
class HeavyArmorChassisController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    HeavyArmorChassisController()
        : Node{get_component_name(), rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , max_translational_velocity_(get_parameter_or("max_translational_velocity", 1.5))
        , max_angular_velocity_(get_parameter_or("max_angular_velocity", 3.0))
        , stick_deadband_(get_parameter_or("stick_deadband", 0.03))
        , require_stick_centered_on_enable_(
              get_parameter_or("require_stick_centered_on_enable", true)) {

        if (!(max_translational_velocity_ > 0.0))
            throw std::invalid_argument("max_translational_velocity must be positive");
        if (!(max_angular_velocity_ > 0.0))
            throw std::invalid_argument("max_angular_velocity must be positive");
        if (!(stick_deadband_ >= 0.0 && stick_deadband_ < 0.5))
            throw std::invalid_argument("stick_deadband must be in [0, 0.5)");

        register_input("/chassis/enable_flag", enable_flag_);
        register_input("/remote/joystick/right", joystick_right_);
        register_input("/remote/joystick/left", joystick_left_);
        register_input("/chassis/climber/override_vx", climber_override_vx_, false);

        register_output("/chassis/control_velocity", chassis_control_velocity_, kNaN, kNaN, kNaN);
    }

    void update() override {
        const bool enabled = *enable_flag_;
        const bool enable_rising = enabled && !previous_enabled_;
        previous_enabled_ = enabled;

        if (!enabled) {
            armed_ = false;
            stick_warned_ = false;
            *chassis_control_velocity_ = {kNaN, kNaN, kNaN};
            return;
        }

        if (enable_rising) {
            armed_ = false;
            stick_warned_ = false;
        }

        const Eigen::Vector2d right = *joystick_right_;
        const Eigen::Vector2d left = *joystick_left_;

        if (!armed_) {
            const bool centered = std::abs(right.x()) < kCenterThreshold
                               && std::abs(right.y()) < kCenterThreshold
                               && std::abs(left.y()) < kCenterThreshold;
            if (require_stick_centered_on_enable_ && !centered) {
                if (!stick_warned_) {
                    stick_warned_ = true;
                    RCLCPP_WARN(
                        get_logger(),
                        "Joysticks not centered on enable; holding chassis command off until "
                        "centered");
                }
                *chassis_control_velocity_ = {kNaN, kNaN, kNaN};
                return;
            }
            armed_ = true;
        }

        if (climber_override_vx_.ready() && std::isfinite(*climber_override_vx_)) {
            const double vx = std::clamp(
                *climber_override_vx_, -max_translational_velocity_, max_translational_velocity_);
            chassis_control_velocity_->vector << vx, 0.0, 0.0;
            return;
        }

        Eigen::Vector2d translation = right;
        if (!translation.allFinite() || translation.norm() < stick_deadband_) {
            translation.setZero();
        } else if (translation.norm() > 1.0) {
            translation.normalize();
        }

        double yaw_rate = std::isfinite(left.y()) ? left.y() : 0.0;
        if (std::abs(yaw_rate) < stick_deadband_) {
            yaw_rate = 0.0;
        } else {
            yaw_rate = std::clamp(yaw_rate, -1.0, 1.0);
        }

        chassis_control_velocity_->vector << translation * max_translational_velocity_,
            yaw_rate * max_angular_velocity_;
    }

private:
    static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    static constexpr double kCenterThreshold = 0.05;

    const double max_translational_velocity_;
    const double max_angular_velocity_;
    const double stick_deadband_;
    const bool require_stick_centered_on_enable_;

    InputInterface<bool> enable_flag_;
    InputInterface<Eigen::Vector2d> joystick_right_;
    InputInterface<Eigen::Vector2d> joystick_left_;
    InputInterface<double> climber_override_vx_;

    OutputInterface<rmcs_description::BaseLink::DirectionVector> chassis_control_velocity_;

    bool previous_enabled_ = false;
    bool armed_ = false;
    bool stick_warned_ = false;
};

} // namespace rmcs_core::controller::chassis

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::chassis::HeavyArmorChassisController, rmcs_executor::Component)
