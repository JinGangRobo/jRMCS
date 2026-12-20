#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>

#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

#include "filter/alpha_beta_angle_filter.hpp"

namespace rmcs_core::filter {

// Estimates low-lag angular velocity from a 1 kHz encoder angle stream using
// AlphaBetaAngleFilter, bypassing the ~54 ms low-pass lag of C620 RPM feedback.
class AngleVelocityFilter
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    AngleVelocityFilter()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , filter_(build_filter()) {

        register_input(get_parameter("angle").as_string(), angle_);
        const auto alive_name = get_parameter_or<std::string>("alive", "");
        if (!alive_name.empty())
            register_input(alive_name, alive_, false);

        register_output(get_parameter("velocity").as_string(), velocity_, 0.0);
    }

    void before_updating() override {
        filter_.reset();
        *velocity_ = 0.0;
    }

    void update() override {
        if (alive_.ready() && !*alive_) {
            filter_.reset();
            *velocity_ = 0.0;
            return;
        }

        const auto [filtered_angle, filtered_velocity] = filter_.update(*angle_);
        (void)filtered_angle;
        *velocity_ = std::isfinite(filtered_velocity) ? filtered_velocity : 0.0;
    }

private:
    AlphaBetaAngleFilter build_filter() {
        const double dt = get_parameter_or("dt", 0.001);
        if (!(dt > 0.0))
            throw std::invalid_argument("AngleVelocityFilter dt must be positive");

        double alpha = get_parameter_or("alpha", -1.0);
        double beta = get_parameter_or("beta", -1.0);
        if (!(alpha > 0.0 && beta > 0.0)) {
            const double natural_frequency = get_parameter_or("natural_frequency", 35.0);
            const double damping_ratio = get_parameter_or("damping_ratio", 0.85);
            if (!(natural_frequency > 0.0) || !(damping_ratio > 0.0)) {
                throw std::invalid_argument(
                    "AngleVelocityFilter natural_frequency and damping_ratio must be positive");
            }
            const double wn = 2.0 * std::numbers::pi * natural_frequency;
            alpha = std::clamp(2.0 * damping_ratio * wn * dt, 0.0, 1.0);
            beta = std::clamp((wn * dt) * (wn * dt), 0.0, 1.0);
        }

        return AlphaBetaAngleFilter{dt, alpha, beta};
    }

    InputInterface<double> angle_;
    InputInterface<bool> alive_;
    OutputInterface<double> velocity_;
    AlphaBetaAngleFilter filter_;
};

} // namespace rmcs_core::filter

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::filter::AngleVelocityFilter, rmcs_executor::Component)
