// 重型云台控制器（yaw + pitch + 3 摩擦轮 + 拨弹盘）
//
// 一个组件管完云台板上的全部功能：
//   - yaw/pitch：摇杆 → 角度环 → 速度环 → 力矩
//   - 摩擦轮：右拨杆 UP → 软启动 → 3 路速度环
//   - 拨弹：左拨杆 UP 上升沿 → 单发；摩擦未 ready 不拨
//
// 结构参考底盘：
//   主组件只负责遥控、使能、调度
//   单轴细节在 gimbal_axis.hpp
//   摩擦轮在 friction_wheel_group.hpp
//   拨弹在 bullet_feeder_group.hpp
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <string>

#include <eigen3/Eigen/Dense>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>

#include "controller/gimbal/heavy_gimbal_controller/bullet_feeder_group.hpp"
#include "controller/gimbal/heavy_gimbal_controller/friction_wheel_group.hpp"
#include "controller/gimbal/heavy_gimbal_controller/gimbal_axis.hpp"

namespace rmcs_core::controller::gimbal {

class HeavyGimbalController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    HeavyGimbalController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {

        register_input("/remote/joystick/left", joystick_left_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/switch/right", switch_right_);

        // ---------------- yaw ----------------
        GimbalAxis::Config yaw_config;
        yaw_config.prefix = "/gimbal/yaw";
        yaw_config.max_velocity = get_parameter_or("max_velocity", 4.0);
        yaw_config.max_torque = get_parameter_or("max_torque", 2.0);
        yaw_config.joystick_sensitivity = get_parameter_or("joystick_sensitivity", 0.004);
        yaw_config.joystick_deadband = get_parameter_or("joystick_deadband", 0.05);
        yaw_config.joystick_bias = get_parameter_or("joystick_bias_y", 0.0);
        yaw_config.use_imu_velocity = get_parameter_or("use_imu_velocity", true);

        const double yaw_limit = get_parameter_or("yaw_limit", 0.0);
        yaw_config.lower_limit =
            yaw_limit > 0.0 ? -yaw_limit : -GimbalAxis::kInf;
        yaw_config.upper_limit =
            yaw_limit > 0.0 ? yaw_limit : GimbalAxis::kInf;
        // 有限位时不能用 ±π 环绕，否则 240° 行程会被折成 -120°。
        yaw_config.wrap_error = yaw_limit <= 0.0;
        yaw_config.gravity_feedforward = 0.0;

        yaw_config.angle_kp = get_parameter_or("yaw_angle_kp", 15.0);
        yaw_config.angle_ki = get_parameter_or("yaw_angle_ki", 0.01);
        yaw_config.angle_kd = get_parameter_or("yaw_angle_kd", 0.0);
        yaw_config.velocity_kp = get_parameter_or("yaw_velocity_kp", 2.0);
        yaw_config.velocity_ki = get_parameter_or("yaw_velocity_ki", 0.0);
        yaw_config.velocity_kd = get_parameter_or("yaw_velocity_kd", 0.05);

        // ---------------- pitch ----------------
        GimbalAxis::Config pitch_config;
        pitch_config.prefix = "/gimbal/pitch";
        pitch_config.max_velocity = get_parameter_or("max_velocity", 4.0);
        pitch_config.max_torque = get_parameter_or("max_torque", 2.0);
        pitch_config.joystick_sensitivity = get_parameter_or("joystick_sensitivity", 0.004);
        pitch_config.joystick_deadband = get_parameter_or("joystick_deadband", 0.05);
        // 主循环传 -x；这里再用 -bias_x，等价于 -(x - bias_x)。
        pitch_config.joystick_bias = -get_parameter_or("joystick_bias_x", 0.0);
        pitch_config.use_imu_velocity = get_parameter_or("use_imu_velocity", true);

        pitch_config.lower_limit = get_parameter_or("pitch_lower_limit", -0.1);
        pitch_config.upper_limit = get_parameter_or("pitch_upper_limit", 0.8);
        pitch_config.wrap_error = false;
        pitch_config.gravity_feedforward =
            get_parameter_or("pitch_gravity_feedforward", 0.0);

        pitch_config.angle_kp = get_parameter_or("pitch_angle_kp", 10.0);
        pitch_config.angle_ki = get_parameter_or("pitch_angle_ki", 0.01);
        pitch_config.angle_kd = get_parameter_or("pitch_angle_kd", 0.0);
        pitch_config.velocity_kp = get_parameter_or("pitch_velocity_kp", 14.0);
        pitch_config.velocity_ki = get_parameter_or("pitch_velocity_ki", 0.04);
        pitch_config.velocity_kd = get_parameter_or("pitch_velocity_kd", 0.10);

        // ---------------- friction ----------------
        FrictionWheelGroup::Config friction_config;
        friction_config.prefixes = {
            "/gimbal/first_friction", "/gimbal/second_friction",
            "/gimbal/third_friction"};
        friction_config.speed = get_parameter_or("friction_speed", 550.0);
        friction_config.soft_time =
            get_parameter_or("soft_start_stop_time", 1.0);
        friction_config.kp = get_parameter_or("friction_velocity_kp", 0.0034);
        friction_config.ki = get_parameter_or("friction_velocity_ki", 0.0);
        friction_config.kd = get_parameter_or("friction_velocity_kd", 0.0094);
        friction_config.torque_limit =
            get_parameter_or("friction_torque_limit", 0.35);

        // ---------------- feeder ----------------
        BulletFeederGroup::Config feeder_config;
        feeder_config.prefix = "/gimbal/bullet_feeder";
        feeder_config.angle_per_bullet =
            get_parameter_or("feeder_angle_per_bullet", 2.0 * std::numbers::pi / 5.0);
        feeder_config.angle_kp = get_parameter_or("feeder_angle_kp", 5.0);
        feeder_config.angle_ki = get_parameter_or("feeder_angle_ki", 0.0);
        feeder_config.angle_kd = get_parameter_or("feeder_angle_kd", 0.0);
        feeder_config.velocity_kp = get_parameter_or("feeder_velocity_kp", 1.5);
        feeder_config.velocity_ki = get_parameter_or("feeder_velocity_ki", 0.012);
        feeder_config.velocity_kd = get_parameter_or("feeder_velocity_kd", 30.0);
        feeder_config.torque_limit = get_parameter_or("feeder_torque_limit", 3.0);
        feeder_config.jam_torque = get_parameter_or("feeder_jam_torque", 2.5);
        feeder_config.jam_frames = get_parameter_or("feeder_jam_frames", 100);
        feeder_config.jam_cooldown_frames =
            get_parameter_or("feeder_jam_cooldown_frames", 1000);
        feeder_config.startup_frames = get_parameter_or("feeder_startup_frames", 1000);
        feeder_config.require_friction_ready =
            get_parameter_or("feeder_require_friction_ready", true);

        yaw_axis_ = std::make_unique<GimbalAxis>(*this, yaw_config);
        pitch_axis_ = std::make_unique<GimbalAxis>(*this, pitch_config);
        friction_ = std::make_unique<FrictionWheelGroup>(*this, friction_config);
        feeder_ = std::make_unique<BulletFeederGroup>(*this, feeder_config);

        RCLCPP_INFO(
            get_logger(), "Heavy gimbal controller ready. Left switch UP to feed.");
    }

    void update() override {
        const auto now = Clock::now();
        double dt = 1e-3;
        if (has_last_time_)
            dt = std::clamp(
                std::chrono::duration<double>(now - last_time_).count(), 1e-5, 1e-2);
        last_time_ = now;
        has_last_time_ = true;

        if (!joystick_left_.ready() || !switch_left_.ready() || !switch_right_.ready()) {
            disable_all(dt);
            return;
        }

        const auto left = *switch_left_;
        const auto right = *switch_right_;
        if (left == rmcs_msgs::Switch::UNKNOWN || right == rmcs_msgs::Switch::UNKNOWN) {
            disable_all(dt);
            return;
        }
        if (left == rmcs_msgs::Switch::DOWN && right == rmcs_msgs::Switch::DOWN) {
            disable_all(dt);
            return;
        }

        const bool friction_enabled = (right == rmcs_msgs::Switch::UP);
        const bool feed_trigger = (left == rmcs_msgs::Switch::UP);

        friction_->update(friction_enabled, dt);
        feeder_->update(feed_trigger, friction_->is_ready(), true);

        yaw_axis_->update(joystick_left_->y());
        pitch_axis_->update(-joystick_left_->x());
    }

private:
    using Clock = std::chrono::steady_clock;

    void disable_all(double dt) {
        yaw_axis_->disable();
        pitch_axis_->disable();
        friction_->update(false, dt);
        feeder_->update(false, false, false);
    }

    InputInterface<Eigen::Vector2d> joystick_left_;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;

    std::unique_ptr<GimbalAxis> yaw_axis_;
    std::unique_ptr<GimbalAxis> pitch_axis_;
    std::unique_ptr<FrictionWheelGroup> friction_;
    std::unique_ptr<BulletFeederGroup> feeder_;

    Clock::time_point last_time_{};
    bool has_last_time_ = false;
};

} // namespace rmcs_core::controller::gimbal

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::gimbal::HeavyGimbalController, rmcs_executor::Component)
