// 拨弹盘组
//
// 输入：/gimbal/bullet_feeder/{angle, velocity_filtered, alive}
// 输出：/gimbal/bullet_feeder/{control_torque, target_angle}
//
// 单发：拨杆 UP 的上升沿触发一次
// 联锁：摩擦轮未 ready 时不拨
// 防堵：力矩持续超过阈值 → 停一段时间（不做反转退弹）
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <string>

#include <rclcpp/logging.hpp>
#include <rmcs_executor/component.hpp>

#include "controller/pid/pid_calculator.hpp"

namespace rmcs_core::controller::gimbal {

struct BulletFeederGroup {
    static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

    template <typename T>
    using InputInterface = rmcs_executor::Component::InputInterface<T>;

    template <typename T>
    using OutputInterface = rmcs_executor::Component::OutputInterface<T>;

    struct Config {
        std::string prefix = "/gimbal/bullet_feeder";
        double angle_per_bullet = 2.0 * std::numbers::pi / 5.0;

        double angle_kp = 5.0, angle_ki = 0.0, angle_kd = 0.0;
        double velocity_kp = 1.5, velocity_ki = 0.012, velocity_kd = 30.0;
        double torque_limit = 3.0;

        double jam_torque = 2.5;
        int jam_frames = 100;
        int jam_cooldown_frames = 1000;
        int startup_frames = 1000;
        bool require_friction_ready = true;
    };

    rmcs_executor::Component& command;
    Config config;

    InputInterface<double> angle;
    InputInterface<double> velocity;
    InputInterface<bool> alive;
    OutputInterface<double> control_torque;
    OutputInterface<double> target_angle_output;

    controller::pid::PidCalculator angle_pid;
    controller::pid::PidCalculator velocity_pid;

    double target_angle = 0.0;
    bool initialized = false;
    bool last_trigger = false;

    int jam_count = 0;
    int jam_cooldown = 0;
    int startup_tick = 0;

    BulletFeederGroup(rmcs_executor::Component& command, const Config& config)
        : command(command)
        , config(config) {

        command.register_input(config.prefix + "/angle", angle);
        command.register_input(config.prefix + "/velocity_filtered", velocity);
        command.register_input(config.prefix + "/alive", alive);
        command.register_output(config.prefix + "/control_torque", control_torque, kNaN);
        command.register_output(config.prefix + "/target_angle", target_angle_output, 0.0);

        angle_pid.kp = config.angle_kp;
        angle_pid.ki = config.angle_ki;
        angle_pid.kd = config.angle_kd;
        angle_pid.output_min = -20.0;
        angle_pid.output_max = 20.0;
        angle_pid.reset();

        velocity_pid.kp = config.velocity_kp;
        velocity_pid.ki = config.velocity_ki;
        velocity_pid.kd = config.velocity_kd;
        velocity_pid.integral_min = -60.0;
        velocity_pid.integral_max = 60.0;
        velocity_pid.output_min = -config.torque_limit;
        velocity_pid.output_max = config.torque_limit;
        velocity_pid.reset();
    }

    void update(bool feed_trigger, bool friction_ready, bool enabled) {
        if (!enabled) {
            initialized = false;
            target_angle = angle.ready() ? *angle : 0.0;
            last_trigger = false;
            jam_count = 0;
            angle_pid.reset();
            velocity_pid.reset();
            *control_torque = 0.0;
            *target_angle_output = target_angle;
            return;
        }

        if (!alive.ready() || !*alive || !angle.ready() || !velocity.ready()) {
            *control_torque = kNaN;
            angle_pid.reset();
            velocity_pid.reset();
            return;
        }

        if (startup_tick < config.startup_frames) {
            startup_tick++;
            *control_torque = 0.0;
            angle_pid.reset();
            velocity_pid.reset();
            return;
        }

        if (!initialized) {
            target_angle = *angle;
            initialized = true;
        }
        *target_angle_output = target_angle;

        if (jam_cooldown > 0) {
            jam_cooldown--;
            angle_pid.reset();
            velocity_pid.reset();
            *control_torque = 0.0;
            return;
        }

        if (std::abs(*control_torque) > config.jam_torque) {
            if (++jam_count > config.jam_frames) {
                jam_count = 0;
                jam_cooldown = config.jam_cooldown_frames;
                RCLCPP_WARN(
                    rclcpp::get_logger("BulletFeeder"),
                    "Bullet feeder jammed! Cooling down...");
            }
        } else {
            jam_count = 0;
        }

        const bool ready = !config.require_friction_ready || friction_ready;
        if (ready && feed_trigger && !last_trigger)
            target_angle += config.angle_per_bullet;
        last_trigger = feed_trigger;

        const double target_velocity = angle_pid.update(target_angle - *angle);
        *control_torque = velocity_pid.update(target_velocity - *velocity);
    }
};

} // namespace rmcs_core::controller::gimbal
