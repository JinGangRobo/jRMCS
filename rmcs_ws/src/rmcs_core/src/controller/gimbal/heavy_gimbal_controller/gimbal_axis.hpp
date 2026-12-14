// 单轴云台控制：角度环 + 速度环 + 前馈 + 限位
//
// 一个 GimbalAxis 管一个轴（yaw 或 pitch）：
//   摇杆 → 目标角 → 角度 PID → 目标速度 → 速度 PID → 力矩
//
// 特点：
//   - yaw 有限位时用直接误差；yaw 不限位（滑环）时才做 ±π 环绕
//   - 速度反馈优先用 /gimbal/.../velocity_imu；没有就退回电机速度
//   - pitch 可以加重力前馈
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <string>

#include <rmcs_executor/component.hpp>

#include "controller/pid/pid_calculator.hpp"

namespace rmcs_core::controller::gimbal {

struct GimbalAxis {
    static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    static constexpr double kInf = std::numeric_limits<double>::infinity();

    template <typename T>
    using InputInterface = rmcs_executor::Component::InputInterface<T>;

    template <typename T>
    using OutputInterface = rmcs_executor::Component::OutputInterface<T>;

    struct Config {
        std::string prefix;
        double max_velocity = 4.0; // rad/s
        double max_torque = 2.0;   // N·m

        double joystick_sensitivity = 0.004; // rad / 周期
        double joystick_deadband = 0.05;
        double joystick_bias = 0.0;

        double lower_limit = -kInf;
        double upper_limit = kInf;
        bool wrap_error = true;
        double gravity_feedforward = 0.0;
        bool use_imu_velocity = true;

        double angle_kp = 4.0, angle_ki = 0.0, angle_kd = 0.0;
        double velocity_kp = 0.8, velocity_ki = 0.0, velocity_kd = 0.0;
    };

    rmcs_executor::Component& command;
    Config config;

    InputInterface<double> angle;
    InputInterface<double> velocity;
    InputInterface<bool> alive;
    InputInterface<double> velocity_imu;

    OutputInterface<double> control_torque;
    OutputInterface<double> target_angle_output;

    controller::pid::PidCalculator angle_pid;
    controller::pid::PidCalculator velocity_pid;

    double target_angle = 0.0;
    bool initialized = false;

    GimbalAxis(rmcs_executor::Component& command, const Config& config)
        : command(command)
        , config(config) {

        command.register_input(config.prefix + "/angle", angle);
        command.register_input(config.prefix + "/velocity", velocity);
        command.register_input(config.prefix + "/alive", alive);
        command.register_input(config.prefix + "/velocity_imu", velocity_imu, false);

        command.register_output(
            config.prefix + "/control_torque", control_torque, kNaN);
        command.register_output(
            config.prefix + "/target_angle", target_angle_output, kNaN);

        angle_pid.kp = config.angle_kp;
        angle_pid.ki = config.angle_ki;
        angle_pid.kd = config.angle_kd;
        angle_pid.output_min = -config.max_velocity;
        angle_pid.output_max = config.max_velocity;
        angle_pid.reset();

        velocity_pid.kp = config.velocity_kp;
        velocity_pid.ki = config.velocity_ki;
        velocity_pid.kd = config.velocity_kd;
        velocity_pid.output_min = -config.max_torque;
        velocity_pid.output_max = config.max_torque;
        velocity_pid.reset();
    }

    bool inputs_ready() const {
        return angle.ready() && velocity.ready() && alive.ready();
    }

    void disable() {
        initialized = false;
        angle_pid.reset();
        velocity_pid.reset();
        *control_torque = kNaN;
        *target_angle_output = kNaN;
    }

    void update(double joystick) {
        if (!inputs_ready() || !*alive) {
            disable();
            return;
        }

        if (!initialized) {
            target_angle = *angle;
            initialized = true;
        }

        double input = joystick - config.joystick_bias;
        if (std::abs(input) < config.joystick_deadband)
            input = 0.0;

        target_angle += config.joystick_sensitivity * input;
        target_angle = std::clamp(target_angle, config.lower_limit, config.upper_limit);

        double angle_error = target_angle - *angle;
        if (config.wrap_error)
            angle_error = std::remainder(angle_error, 2.0 * std::numbers::pi);

        const double target_velocity = angle_pid.update(angle_error);

        const bool imu_ready = config.use_imu_velocity && velocity_imu.ready();
        const double feedback_velocity = imu_ready ? *velocity_imu : *velocity;

        double torque = velocity_pid.update(target_velocity - feedback_velocity);
        if (config.gravity_feedforward != 0.0)
            torque += config.gravity_feedforward * std::cos(*angle);

        *control_torque =
            std::clamp(torque, -config.max_torque, config.max_torque);
        *target_angle_output = target_angle;
    }
};

} // namespace rmcs_core::controller::gimbal
