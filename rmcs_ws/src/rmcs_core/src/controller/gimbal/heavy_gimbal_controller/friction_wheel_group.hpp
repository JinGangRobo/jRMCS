// 三摩擦轮组
//
// 输入：/gimbal/{first,second,third}_friction/velocity、/alive
// 输出：/gimbal/{first,second,third}_friction/control_torque
//       /gimbal/friction_ready、/gimbal/friction_jammed
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>

#include <rmcs_executor/component.hpp>

#include "controller/pid/pid_calculator.hpp"

namespace rmcs_core::controller::gimbal {

struct FrictionWheelGroup {
    static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

    template <typename T>
    using InputInterface = rmcs_executor::Component::InputInterface<T>;

    template <typename T>
    using OutputInterface = rmcs_executor::Component::OutputInterface<T>;

    struct Config {
        std::array<std::string, 3> prefixes;
        double speed = 550.0;
        double soft_time = 1.0;
        double kp = 0.0034;
        double ki = 0.0;
        double kd = 0.0094;
        double torque_limit = 0.35;
    };

    rmcs_executor::Component& command;
    Config config;

    InputInterface<double> velocity[3];
    InputInterface<bool> alive[3];
    OutputInterface<double> control_torque[3];
    OutputInterface<bool> ready_output;
    OutputInterface<bool> jammed_output;

    controller::pid::PidCalculator pid[3];

    double percentage = 0.0;
    bool ready = false;
    bool jammed = false;

    FrictionWheelGroup(rmcs_executor::Component& command, const Config& config)
        : command(command)
        , config(config) {

        for (int i = 0; i < 3; ++i) {
            command.register_input(config.prefixes[i] + "/velocity", velocity[i]);
            command.register_input(config.prefixes[i] + "/alive", alive[i]);
            command.register_output(
                config.prefixes[i] + "/control_torque", control_torque[i], kNaN);

            pid[i].kp = config.kp;
            pid[i].ki = config.ki;
            pid[i].kd = config.kd;
            pid[i].output_min = -config.torque_limit;
            pid[i].output_max = config.torque_limit;
            pid[i].reset();
        }

        command.register_output("/gimbal/friction_ready", ready_output, false);
        command.register_output("/gimbal/friction_jammed", jammed_output, false);
    }

    bool is_ready() const { return ready; }

    void update(bool enabled, double dt) {
        const double safe_dt = dt > 0.0 ? dt : 1e-3;
        const double step = safe_dt / std::max(config.soft_time, 1e-3);

        percentage += enabled ? step : -step;
        percentage = std::clamp(percentage, 0.0, 1.0);

        const double target = percentage * config.speed;

        bool all_alive = true;
        for (int i = 0; i < 3; ++i) {
            const bool ok =
                velocity[i].ready() && alive[i].ready() && *alive[i];
            if (!ok) {
                all_alive = false;
                pid[i].reset();
                *control_torque[i] = kNaN;
            } else {
                *control_torque[i] = pid[i].update(target - *velocity[i]);
            }
        }

        ready = enabled && all_alive && percentage >= 1.0;
        *ready_output = ready;

        jammed = false;
        if (enabled && percentage >= 1.0) {
            for (int i = 0; i < 3; ++i)
                if (velocity[i].ready() && *velocity[i] < target * 0.5)
                    jammed = true;
        }
        *jammed_output = jammed;
    }
};

} // namespace rmcs_core::controller::gimbal
