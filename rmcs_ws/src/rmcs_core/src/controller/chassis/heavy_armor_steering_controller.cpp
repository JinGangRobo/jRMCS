#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <numbers>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <eigen3/Eigen/Dense>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_core::controller::chassis {

// Unified 4-corner swerve steering controller for HeavyArmorChassis.
// Combines photogate calibration/homing with asymmetric swerve inverse
// kinematics, eliminating intermediate relay interfaces while keeping zero
// internal PIDs: it drives the existing YAML steering dual loops
// (AngleVelocityFilter -> ErrorPidController -> SCurveVelocityController ->
// PidController) and wheel velocity PID loops directly.
//
// Modes:
//   - "monitor":   Read-only photogate check (zero motor command; logs edges).
//   - "calibrate": One-time calibration. Hand-align wheels to mechanical 0 rad
//                  (forward), enable SA; each selected corner rotates +1 turn
//                  at `search_velocity`, records [falling, rising] offsets
//                  relative to 0 rad, verifies vane width, returns to 0 rad,
//                  and prints ready-to-paste YAML lines.
//   - "home":      Normal power-on homing + driving. On SA enable, any unhomed
//                  corner rotates positively until its FIRST edge (falling or
//                  rising), latches absolute mechanical zero from calibrated
//                  offsets, aligns to 0 rad, and hands off seamlessly to
//                  4-corner swerve inverse kinematics (BaseLink: +X forward,
//                  +Y left, +Z CCW yaw).
class HeavyArmorSteeringController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    HeavyArmorSteeringController()
        : Node{get_component_name(), rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , mode_(parse_mode(get_parameter_or<std::string>("mode", "home")))
        , search_velocity_(get_parameter_or("search_velocity", 3.0))
        , align_tolerance_rad_(deg_to_rad(get_parameter_or("align_tolerance_deg", 3.0)))
        , blocked_width_min_rad_(deg_to_rad(get_parameter_or("blocked_width_min_deg", 170.0)))
        , blocked_width_max_rad_(deg_to_rad(get_parameter_or("blocked_width_max_deg", 190.0)))
        , max_home_search_rad_(deg_to_rad(get_parameter_or("max_home_search_deg", 210.0)))
        , max_calibrate_search_rad_(deg_to_rad(get_parameter_or("max_calibrate_search_deg", 420.0)))
        , max_reverse_rad_(deg_to_rad(get_parameter_or("max_reverse_deg", 8.0)))
        , start_still_velocity_(get_parameter_or("start_still_velocity", 0.15))
        , require_stick_centered_on_enable_(
              get_parameter_or("require_stick_centered_on_enable", true))
        , wheel_radius_(get_parameter_or("wheel_radius", 0.105))
        , steering_angle_sign_(get_parameter_or("steering_angle_sign", -1.0))
        , max_wheel_velocity_(get_parameter_or("max_wheel_velocity", 25.0))
        , max_steering_velocity_(get_parameter_or("max_steering_velocity", 22.0))
        , max_wheel_overspeed_(get_parameter_or("max_wheel_overspeed", 60.0))
        , zero_velocity_threshold_(get_parameter_or("zero_velocity_threshold", 0.02))
        , flip_hysteresis_rad_(deg_to_rad(get_parameter_or("flip_hysteresis_deg", 15.0)))
        , brake_on_zero_command_(get_parameter_or("brake_on_zero_command", true))
        , enable_wheel_drive_(get_parameter_or("enable_wheel_drive", true)) {

        validate_parameters();
        parse_axes_parameter("axes", selected_axes_);
        parse_edge_angles();
        parse_wheel_positions();

        register_input("/chassis/enable_flag", enable_flag_);
        register_input("/chassis/control_velocity", chassis_control_velocity_);

        for (std::size_t i = 0; i < kCornerCount; ++i) {
            const auto steer_prefix = "/chassis/" + std::string(kCornerNames[i]) + "_steering";
            const auto wheel_prefix = "/chassis/" + std::string(kCornerNames[i]) + "_wheel";
            auto& axis = axes_[i];

            register_input(steer_prefix + "/angle", axis.angle);
            register_input(steer_prefix + "/velocity", axis.steering_velocity);
            register_input(
                steer_prefix + "/filtered_velocity", axis.steering_filtered_velocity, false);
            register_input(steer_prefix + "/alive", axis.steering_alive);
            register_input(steer_prefix + "/photogate_high", axis.photogate_high);
            register_input(steer_prefix + "/photogate_valid", axis.photogate_valid);
            register_input(steer_prefix + "/photogate_sample", axis.photogate_sample);

            register_input(wheel_prefix + "/velocity", axis.wheel_velocity);
            register_input(wheel_prefix + "/alive", axis.wheel_alive);

            register_output(steer_prefix + "/homed_angle", axis.homed_angle, kNaN);
            register_output(steer_prefix + "/target_angle", axis.target_angle, kNaN);
            register_output(steer_prefix + "/control_angle_error", axis.control_angle_error, kNaN);
            register_output(
                steer_prefix + "/control_velocity_feedforward", axis.control_velocity_feedforward,
                0.0);
            register_output(steer_prefix + "/photogate_state", axis.photogate_state, kNaN);
            register_output(wheel_prefix + "/control_velocity", axis.wheel_control_velocity, kNaN);
        }

        register_output("/chassis/steering/homed", homed_output_, false);
        register_output("/chassis/steering/fault", fault_output_, false);
    }

    void update() override {
        ++tick_count_;

        const auto edges = update_sensors();

        const bool enabled = *enable_flag_;
        const bool enable_rising = enabled && !previous_enabled_;
        previous_enabled_ = enabled;

        update_homed_flag();

        if (mode_ == Mode::kMonitor) {
            fault_latched_ = false;
            *fault_output_ = false;
            reset_outputs();
            return;
        }

        if (!enabled) {
            fault_latched_ = false;
            *fault_output_ = false;
            reset_run_state();
            reset_outputs();
            return;
        }

        if (fault_latched_) {
            *fault_output_ = true;
            reset_outputs();
            return;
        }

        if (enable_rising)
            reset_run_state();

        // Once all 4 corners are homed and aligned in home mode, run kinematics directly.
        if (mode_ == Mode::kHome && all_corners_homed() && aligned_) {
            update_kinematics();
            return;
        }

        if (!armed_) {
            if (require_stick_centered_on_enable_
                && !chassis_control_velocity_->vector.allFinite()) {
                if (!stick_warned_) {
                    stick_warned_ = true;
                    RCLCPP_WARN(
                        get_logger(),
                        "Chassis command not armed (joysticks not centered); holding homing off");
                }
                reset_outputs();
                return;
            }
            armed_ = true;
        }

        if (!check_steering_safe(/*all_corners=*/false))
            return;

        if (mode_ == Mode::kCalibrate) {
            update_calibrate(edges);
        } else {
            update_home(edges);
        }

        update_homed_flag();

        // Seamless zero-latency handoff on the tick alignment finishes.
        if (mode_ == Mode::kHome && all_corners_homed() && aligned_ && !fault_latched_) {
            update_kinematics();
        }
    }

private:
    enum class Mode { kMonitor, kCalibrate, kHome };
    enum class EdgeType { kNone, kFalling, kRising };

    struct EdgeEvent {
        EdgeType type = EdgeType::kNone;
        double angle = kNaN;
    };

    class PhotogateEdgeTracker {
    public:
        static constexpr int kDebounceSamples = 3;

        EdgeEvent update(bool valid, std::uint32_t sample, bool high, double angle) {
            if (!valid) {
                pending_count_ = 0;
                return {};
            }
            if (has_sample_ && sample == last_sample_)
                return {};

            has_sample_ = true;
            last_sample_ = sample;

            if (!initialized_) {
                initialized_ = true;
                stable_high_ = high;
                pending_count_ = 0;
                return {};
            }

            if (high == stable_high_) {
                pending_count_ = 0;
                return {};
            }

            if (pending_count_ == 0 || high != pending_high_) {
                pending_high_ = high;
                pending_angle_ = angle;
                pending_count_ = 1;
            } else {
                ++pending_count_;
            }

            if (pending_count_ >= kDebounceSamples) {
                stable_high_ = pending_high_;
                pending_count_ = 0;
                return {stable_high_ ? EdgeType::kRising : EdgeType::kFalling, pending_angle_};
            }
            return {};
        }

        bool initialized() const { return initialized_; }

    private:
        bool has_sample_ = false;
        std::uint32_t last_sample_ = 0;
        bool initialized_ = false;
        bool stable_high_ = false;
        bool pending_high_ = false;
        double pending_angle_ = kNaN;
        int pending_count_ = 0;
    };

    struct EdgeConfig {
        bool valid = false;
        double falling_offset = kNaN;
        double rising_offset = kNaN;
    };

    struct Axis {
        // Wheel geometry in BaseLink (+X forward, +Y left), meters.
        double pos_x = 0.0;
        double pos_y = 0.0;

        // Steering & photogate inputs.
        InputInterface<double> angle;
        InputInterface<double> steering_velocity;
        InputInterface<double> steering_filtered_velocity;
        InputInterface<bool> steering_alive;
        InputInterface<bool> photogate_high;
        InputInterface<bool> photogate_valid;
        InputInterface<std::uint32_t> photogate_sample;

        // Wheel inputs.
        InputInterface<double> wheel_velocity;
        InputInterface<bool> wheel_alive;

        // Steering & wheel outputs.
        OutputInterface<double> homed_angle;
        OutputInterface<double> target_angle;
        OutputInterface<double> control_angle_error;
        OutputInterface<double> control_velocity_feedforward;
        OutputInterface<double> photogate_state;
        OutputInterface<double> wheel_control_velocity;

        PhotogateEdgeTracker edge_tracker;
        EdgeConfig config;

        // Homing state (persists across SA cycles while steering motor stays alive).
        bool homed = false;
        std::optional<double> zero_angle;
        std::optional<double> home_search_start_angle;

        // Calibration state (per-enable run).
        bool cal_done = false;
        double cal_start_angle = 0.0;
        std::optional<double> cal_falling_angle;
        std::optional<double> cal_rising_angle;
        double cal_falling_offset = kNaN;
        double cal_rising_offset = kNaN;
        double cal_blocked_width = kNaN;

        // Kinematics state (per-enable run).
        std::optional<double> hold_angle_motor;
        int flip_sign = 1;
    };

    static constexpr std::size_t kCornerCount = 4;
    static constexpr int kAlignHoldTicks = 50;
    static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    static constexpr double kTwoPi = 2.0 * std::numbers::pi;
    static constexpr std::array<std::string_view, kCornerCount> kCornerNames = {
        "left_front",
        "left_back",
        "right_back",
        "right_front",
    };

    static double deg_to_rad(double deg) { return deg * std::numbers::pi / 180.0; }
    static double rad_to_deg(double rad) { return rad * 180.0 / std::numbers::pi; }

    static double wrap_to_2pi(double angle) {
        double wrapped = std::fmod(angle, kTwoPi);
        if (wrapped < 0.0)
            wrapped += kTwoPi;
        return wrapped;
    }

    static double wrap_to_pi(double angle) {
        double wrapped = std::remainder(angle, kTwoPi);
        if (wrapped <= -std::numbers::pi)
            wrapped += kTwoPi;
        return wrapped;
    }

    static double steering_velocity(const Axis& axis) {
        if (axis.steering_filtered_velocity.ready()
            && std::isfinite(*axis.steering_filtered_velocity)) {
            return *axis.steering_filtered_velocity;
        }
        return *axis.steering_velocity;
    }

    static Mode parse_mode(const std::string& mode) {
        if (mode == "monitor")
            return Mode::kMonitor;
        if (mode == "calibrate")
            return Mode::kCalibrate;
        if (mode == "home")
            return Mode::kHome;
        throw std::invalid_argument(
            "Unsupported HeavyArmorSteeringController mode '" + mode
            + "' (expected monitor, calibrate, or home)");
    }

    void validate_parameters() const {
        if (!(max_steering_velocity_ > 0.0))
            throw std::invalid_argument("max_steering_velocity must be positive");
        if (!(search_velocity_ > 0.0 && search_velocity_ < max_steering_velocity_))
            throw std::invalid_argument("search_velocity must be in (0, max_steering_velocity)");
        if (!(align_tolerance_rad_ > 0.0 && align_tolerance_rad_ < std::numbers::pi / 4.0))
            throw std::invalid_argument("align_tolerance_deg must be in (0, 45)");
        if (!(blocked_width_min_rad_ > 0.0 && blocked_width_min_rad_ < blocked_width_max_rad_
              && blocked_width_max_rad_ < kTwoPi)) {
            throw std::invalid_argument("Invalid blocked_width_min/max_deg range");
        }
        if (!(wheel_radius_ > 0.0))
            throw std::invalid_argument("wheel_radius must be positive");
        if (!(std::abs(steering_angle_sign_) == 1.0))
            throw std::invalid_argument("steering_angle_sign must be +1.0 or -1.0");
        if (!(max_wheel_velocity_ > 0.0 && max_wheel_overspeed_ > max_wheel_velocity_))
            throw std::invalid_argument("max_wheel_overspeed must exceed max_wheel_velocity > 0");
        if (!(zero_velocity_threshold_ >= 0.0))
            throw std::invalid_argument("zero_velocity_threshold must be non-negative");
        if (!(flip_hysteresis_rad_ >= 0.0 && flip_hysteresis_rad_ < std::numbers::pi / 4.0))
            throw std::invalid_argument("flip_hysteresis_deg must be in [0, 45)");
    }

    void parse_axes_parameter(const std::string& param_name, std::array<bool, kCornerCount>& mask) {
        const std::vector<std::string> default_axes = {
            "left_front", "left_back", "right_back", "right_front"};
        const auto configured = get_parameter_or(param_name, default_axes);
        mask.fill(false);

        for (const auto& name : configured) {
            bool matched = false;
            for (std::size_t i = 0; i < kCornerCount; ++i) {
                if (name == kCornerNames[i]) {
                    mask[i] = true;
                    matched = true;
                    break;
                }
            }
            if (!matched)
                throw std::invalid_argument(
                    "Unknown axis '" + name + "' in parameter '" + param_name + "'");
        }
    }

    void parse_edge_angles() {
        const std::vector<double> unset = {-1.0, -1.0};
        for (std::size_t i = 0; i < kCornerCount; ++i) {
            const auto param_name = std::string(kCornerNames[i]) + "_edge_angles";
            const auto values = get_parameter_or(param_name, unset);
            if (values.size() != 2)
                throw std::invalid_argument(param_name + " must have 2 elements [falling, rising]");

            auto& cfg = axes_[i].config;
            if (std::isfinite(values[0]) && std::isfinite(values[1]) && values[0] >= 0.0
                && values[1] >= 0.0) {
                cfg.falling_offset = wrap_to_2pi(values[0]);
                cfg.rising_offset = wrap_to_2pi(values[1]);
                const double width = wrap_to_2pi(cfg.rising_offset - cfg.falling_offset);
                if (width < blocked_width_min_rad_ || width > blocked_width_max_rad_) {
                    throw std::invalid_argument(
                        param_name + " blocked width out of range ("
                        + std::to_string(rad_to_deg(width)) + " deg)");
                }
                cfg.valid = true;
            } else {
                cfg.valid = false;
            }
        }
    }

    void parse_wheel_positions() {
        const std::array<std::vector<double>, kCornerCount> defaults = {{
            {0.162, 0.186},
            {-0.180, 0.182},
            {-0.180, -0.182},
            {0.162, -0.186},
        }};
        for (std::size_t i = 0; i < kCornerCount; ++i) {
            const auto param_name = std::string(kCornerNames[i]) + "_position";
            const auto pos = get_parameter_or(param_name, defaults[i]);
            if (pos.size() != 2 || !std::isfinite(pos[0]) || !std::isfinite(pos[1]))
                throw std::invalid_argument(param_name + " must have 2 finite elements [x, y] (m)");
            axes_[i].pos_x = pos[0];
            axes_[i].pos_y = pos[1];
        }
    }

    std::array<EdgeEvent, kCornerCount> update_sensors() {
        std::array<EdgeEvent, kCornerCount> edges{};
        for (std::size_t i = 0; i < kCornerCount; ++i) {
            auto& axis = axes_[i];
            const bool alive = *axis.steering_alive && std::isfinite(*axis.angle);
            const bool pg_valid = *axis.photogate_valid;
            const bool pg_high = *axis.photogate_high;

            *axis.photogate_state = pg_valid ? (pg_high ? 1.0 : 0.0) : kNaN;

            if (!alive) {
                axis.homed = false;
                axis.zero_angle.reset();
                if (selected_axes_[i]) {
                    aligned_ = false;
                    align_hold_ticks_ = 0;
                }
            }

            edges[i] = axis.edge_tracker.update(
                pg_valid, *axis.photogate_sample, pg_high, alive ? *axis.angle : kNaN);

            if (axis.homed && axis.zero_angle.has_value() && alive) {
                *axis.homed_angle = *axis.angle - *axis.zero_angle;
            } else {
                *axis.homed_angle = kNaN;
            }

            if (edges[i].type != EdgeType::kNone
                && (mode_ == Mode::kMonitor || (mode_ == Mode::kCalibrate && !*enable_flag_))) {
                RCLCPP_INFO(
                    get_logger(), "[photogate] %s: %s at angle=%.4f rad (%.1f deg)",
                    std::string(kCornerNames[i]).c_str(),
                    edges[i].type == EdgeType::kFalling ? "FALLING (1->0 blocked)"
                                                        : "RISING  (0->1 clear)",
                    edges[i].angle, rad_to_deg(edges[i].angle));
            }
        }

        if (!startup_summary_logged_) {
            bool all_valid = true;
            for (std::size_t i = 0; i < kCornerCount; ++i) {
                if (selected_axes_[i] && !*axes_[i].photogate_valid)
                    all_valid = false;
            }
            if (all_valid || tick_count_ >= 1000) {
                startup_summary_logged_ = true;
                log_photogate_summary();
            }
        }
        return edges;
    }

    void log_photogate_summary() {
        std::ostringstream oss;
        oss << "Photogate status [mode="
            << (mode_ == Mode::kMonitor     ? "monitor"
                : mode_ == Mode::kCalibrate ? "calibrate"
                                            : "home")
            << "]:";
        for (std::size_t i = 0; i < kCornerCount; ++i) {
            const auto& axis = axes_[i];
            oss << " " << kCornerNames[i] << "(valid=" << (*axis.photogate_valid ? 1 : 0)
                << ",high=" << (*axis.photogate_high ? 1 : 0)
                << ",cal=" << (axis.config.valid ? 1 : 0) << ")";
        }
        RCLCPP_INFO(get_logger(), "%s", oss.str().c_str());
    }

    bool check_steering_safe(bool all_corners) {
        for (std::size_t i = 0; i < kCornerCount; ++i) {
            if (!all_corners && !selected_axes_[i])
                continue;
            const auto& axis = axes_[i];
            if (!*axis.steering_alive || !std::isfinite(*axis.angle)) {
                latch_fault("Steering motor offline", i);
                return false;
            }
            const double vel = steering_velocity(axis);
            if (!std::isfinite(vel) || std::abs(vel) > max_steering_velocity_) {
                latch_fault("Steering motor overspeed", i, vel);
                return false;
            }
        }
        return true;
    }

    bool check_wheels_safe() {
        if (!enable_wheel_drive_)
            return true;
        for (std::size_t i = 0; i < kCornerCount; ++i) {
            const auto& axis = axes_[i];
            if (!*axis.wheel_alive) {
                latch_fault("Wheel motor offline", i);
                return false;
            }
            if (!std::isfinite(*axis.wheel_velocity)
                || std::abs(*axis.wheel_velocity) > max_wheel_overspeed_) {
                latch_fault("Wheel motor overspeed", i, *axis.wheel_velocity);
                return false;
            }
        }
        return true;
    }

    void update_calibrate(const std::array<EdgeEvent, kCornerCount>& edges) {
        if (!cal_active_) {
            for (std::size_t i = 0; i < kCornerCount; ++i) {
                if (!selected_axes_[i])
                    continue;
                auto& axis = axes_[i];
                if (!*axis.photogate_valid || !axis.edge_tracker.initialized()) {
                    latch_fault("Photogate invalid/disconnected", i);
                    return;
                }
                const double vel = steering_velocity(axis);
                if (std::abs(vel) > start_still_velocity_) {
                    latch_fault("Steering motor moving at calibration start", i, vel);
                    return;
                }
                axis.cal_done = false;
                axis.cal_start_angle = *axis.angle;
                axis.cal_falling_angle.reset();
                axis.cal_rising_angle.reset();
                axis.zero_angle = axis.cal_start_angle;
                axis.homed = true;
                *axis.homed_angle = 0.0;
            }
            cal_active_ = true;
            RCLCPP_INFO(
                get_logger(),
                "Calibration started (search_velocity=%.2f rad/s): rotating +1 turn to capture "
                "falling & rising edges...",
                search_velocity_);
        }

        bool all_done = true;
        for (std::size_t i = 0; i < kCornerCount; ++i) {
            auto& axis = axes_[i];
            *axis.wheel_control_velocity = kNaN;

            if (!selected_axes_[i]) {
                reset_axis_steering_output(axis);
                continue;
            }

            if (!axis.cal_done) {
                all_done = false;
                if (!*axis.photogate_valid) {
                    latch_fault("Photogate signal lost during calibration", i);
                    return;
                }

                const double delta = *axis.angle - axis.cal_start_angle;
                if (delta < -max_reverse_rad_) {
                    latch_fault("Steering reversed during calibration", i, rad_to_deg(delta));
                    return;
                }
                if (delta > max_calibrate_search_rad_) {
                    latch_fault(
                        "Calibration exceeded max travel without capturing both edges", i,
                        rad_to_deg(delta));
                    return;
                }

                if (edges[i].type == EdgeType::kFalling && !axis.cal_falling_angle.has_value()
                    && std::isfinite(edges[i].angle)) {
                    axis.cal_falling_angle = edges[i].angle;
                    RCLCPP_INFO(
                        get_logger(), "[calibrate] %s captured FALLING edge at +%.2f deg",
                        std::string(kCornerNames[i]).c_str(),
                        rad_to_deg(wrap_to_2pi(*axis.cal_falling_angle - axis.cal_start_angle)));
                } else if (
                    edges[i].type == EdgeType::kRising && !axis.cal_rising_angle.has_value()
                    && std::isfinite(edges[i].angle)) {
                    axis.cal_rising_angle = edges[i].angle;
                    RCLCPP_INFO(
                        get_logger(), "[calibrate] %s captured RISING  edge at +%.2f deg",
                        std::string(kCornerNames[i]).c_str(),
                        rad_to_deg(wrap_to_2pi(*axis.cal_rising_angle - axis.cal_start_angle)));
                }

                if (axis.cal_falling_angle.has_value() && axis.cal_rising_angle.has_value()) {
                    axis.cal_falling_offset =
                        wrap_to_2pi(*axis.cal_falling_angle - axis.cal_start_angle);
                    axis.cal_rising_offset =
                        wrap_to_2pi(*axis.cal_rising_angle - axis.cal_start_angle);
                    axis.cal_blocked_width =
                        wrap_to_2pi(axis.cal_rising_offset - axis.cal_falling_offset);

                    if (axis.cal_blocked_width < blocked_width_min_rad_
                        || axis.cal_blocked_width > blocked_width_max_rad_) {
                        latch_fault(
                            "Calibrated photogate blocked width out of range (deg)", i,
                            rad_to_deg(axis.cal_blocked_width));
                        return;
                    }
                    axis.cal_done = true;
                }
            }

            if (!axis.cal_done) {
                command_axis_search(axis);
            } else {
                const double homed_ang = *axis.angle - axis.cal_start_angle;
                *axis.homed_angle = homed_ang;
                command_axis_angle(axis, 0.0, homed_ang);
            }
        }

        if (all_done && !cal_printed_) {
            cal_printed_ = true;
            print_calibration_yaml();
        }
    }

    void print_calibration_yaml() {
        std::ostringstream oss;
        oss << "\n========== Photogate Calibration Complete (copy into "
               "heavy-armor-chassis.yaml) ==========\n";
        for (std::size_t i = 0; i < kCornerCount; ++i) {
            if (!selected_axes_[i])
                continue;
            const auto& axis = axes_[i];
            char line[256];
            std::snprintf(
                line, sizeof(line),
                "    %s_edge_angles: [%.6f, %.6f]  # fall=%.2f deg, rise=%.2f deg, width=%.2f "
                "deg\n",
                std::string(kCornerNames[i]).c_str(), axis.cal_falling_offset,
                axis.cal_rising_offset, rad_to_deg(axis.cal_falling_offset),
                rad_to_deg(axis.cal_rising_offset), rad_to_deg(axis.cal_blocked_width));
            oss << line;
        }
        oss << "==================================================================================="
               "====";
        RCLCPP_INFO(get_logger(), "%s", oss.str().c_str());
    }

    void update_home(const std::array<EdgeEvent, kCornerCount>& edges) {
        for (std::size_t i = 0; i < kCornerCount; ++i) {
            if (selected_axes_[i] && !axes_[i].config.valid) {
                latch_fault("Missing calibrated *_edge_angles (run mode: calibrate first)", i);
                return;
            }
        }

        for (std::size_t i = 0; i < kCornerCount; ++i) {
            if (!selected_axes_[i])
                continue;
            auto& axis = axes_[i];
            if (axis.homed)
                continue;

            if (!*axis.photogate_valid || !axis.edge_tracker.initialized()) {
                latch_fault("Photogate invalid/disconnected during homing", i);
                return;
            }

            if (!axis.home_search_start_angle.has_value())
                axis.home_search_start_angle = *axis.angle;

            const double delta = *axis.angle - *axis.home_search_start_angle;
            if (delta < -max_reverse_rad_) {
                latch_fault("Steering reversed during homing", i, rad_to_deg(delta));
                return;
            }
            if (delta > max_home_search_rad_) {
                latch_fault(
                    "Homing exceeded max travel without finding an edge (deg)", i,
                    rad_to_deg(delta));
                return;
            }

            if (edges[i].type != EdgeType::kNone && std::isfinite(edges[i].angle)) {
                const double edge_offset = (edges[i].type == EdgeType::kFalling)
                                             ? axis.config.falling_offset
                                             : axis.config.rising_offset;
                axis.zero_angle = edges[i].angle - edge_offset;
                axis.homed = true;
                *axis.homed_angle = *axis.angle - *axis.zero_angle;
                RCLCPP_INFO(
                    get_logger(),
                    "[home] %s homed via %s edge (searched +%.1f deg -> mech_angle=%.1f deg)",
                    std::string(kCornerNames[i]).c_str(),
                    edges[i].type == EdgeType::kFalling ? "FALLING" : "RISING", rad_to_deg(delta),
                    rad_to_deg(wrap_to_pi(*axis.homed_angle)));
            }
        }

        bool any_selected = false;
        bool all_homed = true;
        bool all_aligned = true;

        for (std::size_t i = 0; i < kCornerCount; ++i) {
            auto& axis = axes_[i];
            *axis.wheel_control_velocity = kNaN;

            if (!selected_axes_[i]) {
                reset_axis_steering_output(axis);
                continue;
            }

            any_selected = true;
            if (!axis.homed) {
                all_homed = false;
                all_aligned = false;
                command_axis_search(axis);
            } else {
                const double homed_ang = *axis.angle - *axis.zero_angle;
                *axis.homed_angle = homed_ang;
                const double err = command_axis_angle(axis, 0.0, homed_ang);
                if (std::abs(err) > align_tolerance_rad_)
                    all_aligned = false;
            }
        }

        if (any_selected && all_homed && all_aligned) {
            if (++align_hold_ticks_ >= kAlignHoldTicks) {
                aligned_ = true;
                RCLCPP_INFO(
                    get_logger(),
                    "[home] All steering corners homed and aligned at 0 deg; handing over to "
                    "chassis kinematics");
            }
        } else {
            align_hold_ticks_ = 0;
        }
    }

    void update_kinematics() {
        if (!check_steering_safe(/*all_corners=*/true) || !check_wheels_safe())
            return;

        if (!was_running_kinematics_) {
            was_running_kinematics_ = true;
            for (auto& axis : axes_) {
                const double homed = *axis.homed_angle;
                axis.hold_angle_motor =
                    (std::abs(wrap_to_pi(homed)) < deg_to_rad(5.0)) ? 0.0 : homed;
                axis.flip_sign = 1;
            }
            RCLCPP_INFO(get_logger(), "Steering kinematics active");
        }

        const Eigen::Vector3d cmd = chassis_control_velocity_->vector;
        if (!cmd.allFinite()) {
            // Waiting for joysticks centered on enable: hold current steering angles, wheels off.
            for (auto& axis : axes_) {
                if (!axis.hold_angle_motor.has_value())
                    axis.hold_angle_motor = *axis.homed_angle;
                command_axis_angle(axis, *axis.hold_angle_motor, *axis.homed_angle);
                *axis.wheel_control_velocity = kNaN;
            }
            return;
        }

        const double vx = cmd.x();
        const double vy = cmd.y();
        const double wz = cmd.z();

        std::array<double, kCornerCount> wheel_targets{};
        double max_abs_wheel_vel = 0.0;

        for (std::size_t i = 0; i < kCornerCount; ++i) {
            auto& axis = axes_[i];
            const double homed_motor = *axis.homed_angle;
            const double theta_ccw = steering_angle_sign_ * homed_motor;

            const double v_ix = vx - wz * axis.pos_y;
            const double v_iy = vy + wz * axis.pos_x;
            const double speed_i = std::hypot(v_ix, v_iy);

            if (speed_i < zero_velocity_threshold_) {
                if (!axis.hold_angle_motor.has_value())
                    axis.hold_angle_motor = homed_motor;
                command_axis_angle(axis, *axis.hold_angle_motor, homed_motor);
                wheel_targets[i] = (enable_wheel_drive_ && brake_on_zero_command_) ? 0.0 : kNaN;
                continue;
            }

            axis.hold_angle_motor.reset();

            const double target_ccw = std::atan2(v_iy, v_ix);
            const double err_direct = wrap_to_pi(target_ccw - theta_ccw);
            const double err_flipped = wrap_to_pi(target_ccw + std::numbers::pi - theta_ccw);

            // Optimal-arc (+/-90 deg) with hysteresis to avoid chatter right on the 90 deg line.
            const double switch_threshold = (std::numbers::pi / 2.0) + flip_hysteresis_rad_;
            if (axis.flip_sign > 0) {
                if (std::abs(err_direct) > switch_threshold)
                    axis.flip_sign = -1;
            } else {
                if (std::abs(err_flipped) > switch_threshold)
                    axis.flip_sign = 1;
            }

            const double err_ccw = (axis.flip_sign > 0) ? err_direct : err_flipped;
            const double err_motor = steering_angle_sign_ * err_ccw;

            *axis.target_angle = homed_motor + err_motor;
            *axis.control_angle_error = err_motor;
            *axis.control_velocity_feedforward = 0.0;

            if (enable_wheel_drive_) {
                // Cosine projection onto current physical wheel heading: smoothly flips sign on
                // reverse heading and attenuates wheel drive while steering swings into alignment.
                const double projected_v = v_ix * std::cos(theta_ccw) + v_iy * std::sin(theta_ccw);
                const double omega_wheel = projected_v / wheel_radius_;
                wheel_targets[i] = omega_wheel;
                max_abs_wheel_vel = std::max(max_abs_wheel_vel, std::abs(omega_wheel));
            } else {
                wheel_targets[i] = kNaN;
            }
        }

        // Proportionally scale all 4 wheel speeds if any corner exceeds max_wheel_velocity_.
        const double scale = (max_abs_wheel_vel > max_wheel_velocity_)
                               ? (max_wheel_velocity_ / max_abs_wheel_vel)
                               : 1.0;

        for (std::size_t i = 0; i < kCornerCount; ++i) {
            *axes_[i].wheel_control_velocity =
                std::isfinite(wheel_targets[i]) ? (wheel_targets[i] * scale) : kNaN;
        }
    }

    void command_axis_search(Axis& axis) const {
        *axis.target_angle = kNaN;
        *axis.control_angle_error = 0.0;
        *axis.control_velocity_feedforward = search_velocity_;
    }

    static double command_axis_angle(Axis& axis, double target_motor, double current_motor) {
        const double err = wrap_to_pi(target_motor - current_motor);
        *axis.target_angle = target_motor;
        *axis.control_angle_error = err;
        *axis.control_velocity_feedforward = 0.0;
        return err;
    }

    static void reset_axis_steering_output(Axis& axis) {
        *axis.target_angle = kNaN;
        *axis.control_angle_error = kNaN;
        *axis.control_velocity_feedforward = 0.0;
    }

    void reset_outputs() {
        for (auto& axis : axes_) {
            reset_axis_steering_output(axis);
            *axis.wheel_control_velocity = kNaN;
        }
    }

    void reset_run_state() {
        armed_ = false;
        stick_warned_ = false;
        cal_active_ = false;
        cal_printed_ = false;
        align_hold_ticks_ = 0;
        was_running_kinematics_ = false;
        for (auto& axis : axes_) {
            axis.cal_done = false;
            axis.cal_falling_angle.reset();
            axis.cal_rising_angle.reset();
            axis.home_search_start_angle.reset();
            axis.hold_angle_motor.reset();
            axis.flip_sign = 1;
        }
    }

    bool all_corners_homed() const {
        for (const auto& axis : axes_) {
            if (!axis.homed || !std::isfinite(*axis.homed_angle))
                return false;
        }
        return true;
    }

    void update_homed_flag() {
        bool any_selected = false;
        bool all_homed = true;
        for (std::size_t i = 0; i < kCornerCount; ++i) {
            if (!selected_axes_[i])
                continue;
            any_selected = true;
            if (!axes_[i].homed)
                all_homed = false;
        }
        *homed_output_ = any_selected && all_homed;
    }

    void latch_fault(const char* reason, std::size_t index, double value = kNaN) {
        fault_latched_ = true;
        *fault_output_ = true;
        was_running_kinematics_ = false;
        reset_outputs();
        if (std::isfinite(value)) {
            RCLCPP_ERROR(
                get_logger(), "%s on %s (value=%.4f); latching fault until SA is disabled", reason,
                std::string(kCornerNames[index]).c_str(), value);
        } else {
            RCLCPP_ERROR(
                get_logger(), "%s on %s; latching fault until SA is disabled", reason,
                std::string(kCornerNames[index]).c_str());
        }
    }

    const Mode mode_;
    const double search_velocity_;
    const double align_tolerance_rad_;
    const double blocked_width_min_rad_;
    const double blocked_width_max_rad_;
    const double max_home_search_rad_;
    const double max_calibrate_search_rad_;
    const double max_reverse_rad_;
    const double start_still_velocity_;
    const bool require_stick_centered_on_enable_;
    const double wheel_radius_;
    const double steering_angle_sign_;
    const double max_wheel_velocity_;
    const double max_steering_velocity_;
    const double max_wheel_overspeed_;
    const double zero_velocity_threshold_;
    const double flip_hysteresis_rad_;
    const bool brake_on_zero_command_;
    const bool enable_wheel_drive_;

    std::array<bool, kCornerCount> selected_axes_{};

    InputInterface<bool> enable_flag_;
    InputInterface<rmcs_description::BaseLink::DirectionVector> chassis_control_velocity_;
    std::array<Axis, kCornerCount> axes_;

    OutputInterface<bool> homed_output_;
    OutputInterface<bool> fault_output_;

    std::uint64_t tick_count_ = 0;
    bool startup_summary_logged_ = false;
    bool previous_enabled_ = false;
    bool armed_ = false;
    bool stick_warned_ = false;
    bool fault_latched_ = false;
    bool cal_active_ = false;
    bool cal_printed_ = false;
    bool aligned_ = false;
    int align_hold_ticks_ = 0;
    bool was_running_kinematics_ = false;
};

} // namespace rmcs_core::controller::chassis

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::chassis::HeavyArmorSteeringController, rmcs_executor::Component)
