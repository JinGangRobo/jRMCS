#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>

namespace rmcs_core::controller::chassis {

// Stair-climbing coordinator for HeavyArmorChassis:
//   - ID 5 (CAN1 left / CAN2 right): track drive M3508 motors
//   - ID 6 (CAN1 left / CAN2 right): rear leg lift M3508 motors
//   - Chassis-mounted C-board BMI088 IMU (`/chassis/pitch_imu`, nose-up positive)
//
// Contains no internal motor PID: outputs velocity setpoints (with optional
// left-right synchronization adjustment) to the 4 YAML PidController instances,
// plus optional `/chassis/climber/override_vx` to coordinate the 4-corner swerve
// chassis during automatic climbing.
//
// ET08A switch controls (while SA is enabled):
//   - SC (switch_left) == UP:     IDLE (normal driving; climber motors at NaN)
//   - SC (switch_left) == MIDDLE: MANUAL test mode (requires SB=MIDDLE & SD=DOWN first)
//       * SD (switch_sd) == UP:   drive tracks at `track_velocity`
//       * SB (switch_right) == DOWN: deploy rear legs (+`leg_deploy_velocity`)
//       * SB (switch_right) == UP:   retract rear legs (-`leg_retract_velocity`)
//       * SB (switch_right) == MIDDLE: stop/hold rear legs
//   - SC (switch_left) == DOWN:   AUTO climb state machine (edge-triggered,
//                                 gated by `enable_auto_climb` parameter)
class HeavyArmorClimberController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    HeavyArmorClimberController()
        : Node{get_component_name(), rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , enable_track_drive_(get_parameter_or("enable_track_drive", true))
        , enable_rear_leg_drive_(get_parameter_or("enable_rear_leg_drive", true))
        , enable_auto_climb_(get_parameter_or("enable_auto_climb", false))
        , track_velocity_(get_parameter_or("track_velocity", 8.0))
        , leg_deploy_velocity_(get_parameter_or("leg_deploy_velocity", 5.0))
        , leg_retract_velocity_(get_parameter_or("leg_retract_velocity", 5.0))
        , track_sync_gain_(get_parameter_or("track_sync_gain", 0.0))
        , leg_sync_gain_(get_parameter_or("leg_sync_gain", 0.0))
        , hold_leg_on_stop_(get_parameter_or("hold_leg_on_stop", false))
        , max_track_overspeed_(get_parameter_or("max_track_overspeed", 45.0))
        , max_leg_overspeed_(get_parameter_or("max_leg_overspeed", 40.0))
        , leg_blocked_torque_(get_parameter_or("leg_blocked_torque", 1.5))
        , leg_blocked_velocity_(get_parameter_or("leg_blocked_velocity", 0.4))
        , leg_blocked_confirm_ticks_(get_parameter_or("leg_blocked_confirm_ms", 80))
        , approach_pitch_rad_(deg_to_rad(get_parameter_or("approach_pitch_deg", 18.0)))
        , leveled_pitch_rad_(deg_to_rad(get_parameter_or("leveled_pitch_deg", 4.0)))
        , pitch_confirm_ticks_(get_parameter_or("pitch_confirm_ms", 50))
        , approach_vx_(get_parameter_or("approach_vx", 0.4))
        , deploy_vx_(get_parameter_or("deploy_vx", 0.15))
        , dash_vx_(get_parameter_or("dash_vx", 0.6))
        , retract_vx_(get_parameter_or("retract_vx", 0.15))
        , approach_timeout_ticks_(sec_to_ticks(get_parameter_or("approach_timeout_s", 6.0)))
        , leg_timeout_ticks_(sec_to_ticks(get_parameter_or("leg_timeout_s", 5.0)))
        , dash_min_ticks_(sec_to_ticks(get_parameter_or("dash_min_s", 0.3)))
        , dash_timeout_ticks_(sec_to_ticks(get_parameter_or("dash_timeout_s", 4.0))) {

        if (!(track_velocity_ > 0.0 && track_velocity_ < max_track_overspeed_))
            throw std::invalid_argument("track_velocity must be in (0, max_track_overspeed)");
        if (!(leg_deploy_velocity_ > 0.0 && leg_deploy_velocity_ < max_leg_overspeed_))
            throw std::invalid_argument("leg_deploy_velocity must be in (0, max_leg_overspeed)");
        if (!(leg_retract_velocity_ > 0.0 && leg_retract_velocity_ < max_leg_overspeed_))
            throw std::invalid_argument("leg_retract_velocity must be in (0, max_leg_overspeed)");
        if (!(track_sync_gain_ >= 0.0 && leg_sync_gain_ >= 0.0))
            throw std::invalid_argument("sync gains must be non-negative");
        if (!(leg_blocked_torque_ > 0.0 && leg_blocked_velocity_ > 0.0
              && leg_blocked_confirm_ticks_ > 0)) {
            throw std::invalid_argument("leg_blocked thresholds must be positive");
        }

        register_input("/chassis/enable_flag", enable_flag_);
        register_input("/remote/switch/left", switch_sc_);
        register_input("/remote/switch/right", switch_sb_);
        register_input("/remote/switch/sd", switch_sd_);
        register_input("/chassis/pitch_imu", pitch_imu_);
        register_input("/chassis/roll_imu", roll_imu_);

        register_pair(
            tracks_, {"/chassis/climber/left_track", "/chassis/climber/right_track"},
            {"Left track", "Right track"}, /*with_torque=*/false);
        register_pair(
            legs_, {"/chassis/climber/left_rear_leg", "/chassis/climber/right_rear_leg"},
            {"Left rear leg", "Right rear leg"}, /*with_torque=*/true);

        register_output("/chassis/climber/override_vx", override_vx_, kNaN);
        register_output("/chassis/climber/state", state_output_, 0.0);
        register_output("/chassis/climber/leg_blocked", leg_blocked_output_, false);
        register_output("/chassis/climber/fault", fault_output_, false);
    }

    void update() override {
        using rmcs_msgs::Switch;

        const bool enabled = *enable_flag_;
        const Switch sc = *switch_sc_;
        const Switch sb = *switch_sb_;
        const Switch sd = *switch_sd_;

        const bool sc_entered_auto = (prev_sc_ != Switch::DOWN && sc == Switch::DOWN);
        prev_sc_ = sc;

        if (!enabled || sc == Switch::UNKNOWN || sc == Switch::UP) {
            if (state_ != State::kIdle)
                RCLCPP_INFO(get_logger(), "[climber] Returning to IDLE");
            reset_state();
            reset_outputs();
            return;
        }

        if (fault_latched_) {
            *state_output_ = -1.0;
            *fault_output_ = true;
            *leg_blocked_output_ = false;
            reset_outputs();
            return;
        }

        if (sc == Switch::MIDDLE) {
            if (state_ != State::kManual) {
                reset_auto_timers();
                state_ = State::kManual;
                manual_armed_ = false;
                manual_warned_ = false;
                manual_blocked_dir_ = 0;
                leg_blocked_ticks_ = 0;
                RCLCPP_INFO(get_logger(), "[climber] Entered MANUAL mode (SC=MIDDLE)");
            }
            update_manual(sb, sd);
            return;
        }

        // SC == Switch::DOWN: automatic climbing state machine.
        if (state_ == State::kIdle || state_ == State::kManual) {
            if (!sc_entered_auto) {
                if (!auto_entry_warned_) {
                    auto_entry_warned_ = true;
                    RCLCPP_WARN(
                        get_logger(),
                        "[climber] SC was already DOWN on enable; switch SC to UP/MIDDLE then "
                        "DOWN to trigger auto climb");
                }
                *state_output_ = 0.0;
                reset_outputs();
                return;
            }
            if (!enable_auto_climb_) {
                if (!auto_disabled_warned_) {
                    auto_disabled_warned_ = true;
                    RCLCPP_WARN(
                        get_logger(),
                        "[climber] Auto climb is disabled (enable_auto_climb=false); verify "
                        "motor directions & IMU pitch in SC=MIDDLE manual mode first");
                }
                *state_output_ = 0.0;
                reset_outputs();
                return;
            }
            enter_auto_state(State::kAutoApproach, "SC switched to DOWN");
        }

        update_auto();
    }

private:
    enum class State {
        kIdle,
        kManual,
        kAutoApproach,
        kAutoDeploy,
        kAutoDash,
        kAutoRetract,
        kAutoDone,
    };

    struct MotorChannel {
        const char* label = "";
        InputInterface<double> velocity;
        InputInterface<double> torque;
        InputInterface<bool> alive;
        OutputInterface<double> control_velocity;
    };

    using MotorPair = std::array<MotorChannel, 2>; // [0] left, [1] right

    static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

    static double deg_to_rad(double deg) { return deg * std::numbers::pi / 180.0; }
    static int sec_to_ticks(double sec) { return std::max(1, static_cast<int>(sec * 1000.0)); }

    void register_pair(
        MotorPair& pair, const std::array<const char*, 2>& prefixes,
        const std::array<const char*, 2>& labels, bool with_torque) {
        for (std::size_t i = 0; i < pair.size(); ++i) {
            const std::string prefix(prefixes[i]);
            pair[i].label = labels[i];
            register_input(prefix + "/velocity", pair[i].velocity);
            register_input(prefix + "/alive", pair[i].alive);
            if (with_torque)
                register_input(prefix + "/torque", pair[i].torque);
            register_output(prefix + "/control_velocity", pair[i].control_velocity, kNaN);
        }
    }

    bool check_pair_safe(const MotorPair& pair, bool check_torque, double max_overspeed) {
        for (const auto& motor : pair) {
            const bool feedback_ok = *motor.alive && std::isfinite(*motor.velocity)
                                  && (!check_torque || std::isfinite(*motor.torque));
            if (!feedback_ok) {
                latch_fault((std::string(motor.label) + " motor offline").c_str());
                return false;
            }
            if (std::abs(*motor.velocity) > max_overspeed) {
                latch_fault(
                    (std::string(motor.label) + " motor overspeed").c_str(), *motor.velocity);
                return false;
            }
        }
        return true;
    }

    bool check_motors_safe(bool need_track, bool need_leg) {
        if (need_track && enable_track_drive_
            && !check_pair_safe(tracks_, /*check_torque=*/false, max_track_overspeed_)) {
            return false;
        }
        if (need_leg && enable_rear_leg_drive_
            && !check_pair_safe(legs_, /*check_torque=*/true, max_leg_overspeed_)) {
            return false;
        }
        return true;
    }

    bool update_leg_blocked_detector(bool leg_moving) {
        if (!leg_moving || !enable_rear_leg_drive_) {
            leg_blocked_ticks_ = 0;
            *leg_blocked_output_ = false;
            return false;
        }
        const bool any_blocked = std::any_of(legs_.begin(), legs_.end(), [this](const auto& leg) {
            return std::abs(*leg.torque) >= leg_blocked_torque_
                && std::abs(*leg.velocity) <= leg_blocked_velocity_;
        });
        leg_blocked_ticks_ = any_blocked ? (leg_blocked_ticks_ + 1) : 0;
        const bool confirmed = leg_blocked_ticks_ >= leg_blocked_confirm_ticks_;
        *leg_blocked_output_ = confirmed;
        return confirmed;
    }

    static void command_pair(MotorPair& pair, bool enabled, double target_vel, double sync_gain) {
        if (!enabled || !std::isfinite(target_vel)) {
            *pair[0].control_velocity = kNaN;
            *pair[1].control_velocity = kNaN;
            return;
        }
        const double sync = sync_gain * (*pair[1].velocity - *pair[0].velocity);
        *pair[0].control_velocity = target_vel + sync;
        *pair[1].control_velocity = target_vel - sync;
    }

    void command_tracks(double target_vel) {
        command_pair(tracks_, enable_track_drive_, target_vel, track_sync_gain_);
    }

    void command_legs(double target_vel) {
        command_pair(legs_, enable_rear_leg_drive_, target_vel, leg_sync_gain_);
    }

    double leg_stop_command() const { return hold_leg_on_stop_ ? 0.0 : kNaN; }

    void update_manual(rmcs_msgs::Switch sb, rmcs_msgs::Switch sd) {
        using rmcs_msgs::Switch;
        *state_output_ = 1.0;
        *override_vx_ = kNaN;

        if (!manual_armed_) {
            const bool safe_neutral = (sb == Switch::MIDDLE && sd != Switch::UP);
            if (!safe_neutral) {
                if (!manual_warned_) {
                    manual_warned_ = true;
                    RCLCPP_WARN(
                        get_logger(),
                        "[climber] Set SB=MIDDLE and SD=DOWN before using manual climber mode");
                }
                reset_outputs();
                return;
            }
            manual_armed_ = true;
        }

        const bool want_track = (sd == Switch::UP);
        const int leg_dir = (sb == Switch::DOWN) ? +1 : (sb == Switch::UP) ? -1 : 0;

        if (!check_motors_safe(want_track, leg_dir != 0 || hold_leg_on_stop_))
            return;

        command_tracks(want_track ? track_velocity_ : kNaN);

        if (leg_dir == 0) {
            manual_blocked_dir_ = 0;
            update_leg_blocked_detector(false);
            command_legs(leg_stop_command());
            return;
        }

        if (leg_dir != manual_blocked_dir_) {
            manual_blocked_dir_ = 0;
            const double leg_vel = (leg_dir > 0) ? leg_deploy_velocity_ : -leg_retract_velocity_;
            command_legs(leg_vel);
            if (update_leg_blocked_detector(true)) {
                manual_blocked_dir_ = leg_dir;
                command_legs(leg_stop_command());
                RCLCPP_INFO(
                    get_logger(),
                    "[climber] Rear leg %s end-stop detected (L=%.2f Nm, R=%.2f Nm); stopping leg",
                    leg_dir > 0 ? "DEPLOY" : "RETRACT", *legs_[0].torque, *legs_[1].torque);
            }
        } else {
            *leg_blocked_output_ = true;
            command_legs(leg_stop_command());
        }
    }

    void enter_auto_state(State next, const char* reason) {
        state_ = next;
        state_ticks_ = 0;
        pitch_confirm_count_ = 0;
        leg_blocked_ticks_ = 0;
        *leg_blocked_output_ = false;
        RCLCPP_INFO(
            get_logger(), "[climber] -> %s (%s, pitch=%.1f deg, roll=%.1f deg)", state_name(next),
            reason, *pitch_imu_ * 180.0 / std::numbers::pi, *roll_imu_ * 180.0 / std::numbers::pi);
    }

    void update_auto() {
        ++state_ticks_;

        if (state_ == State::kAutoDone) {
            *state_output_ = 50.0;
            *override_vx_ = kNaN;
            command_tracks(kNaN);
            command_legs(leg_stop_command());
            return;
        }

        if (!check_motors_safe(true, true))
            return;

        if (!std::isfinite(*pitch_imu_)) {
            latch_fault("Chassis IMU pitch is non-finite");
            return;
        }

        switch (state_) {
        case State::kAutoApproach:
            *state_output_ = 10.0;
            *override_vx_ = approach_vx_;
            command_tracks(track_velocity_);
            command_legs(leg_stop_command());

            if (*pitch_imu_ >= approach_pitch_rad_) {
                if (++pitch_confirm_count_ >= pitch_confirm_ticks_)
                    enter_auto_state(State::kAutoDeploy, "nose pitch reached approach threshold");
            } else {
                pitch_confirm_count_ = 0;
            }
            if (state_ticks_ >= approach_timeout_ticks_)
                latch_fault("Auto climb APPROACH timeout without detecting stair pitch");
            break;

        case State::kAutoDeploy:
            *state_output_ = 20.0;
            *override_vx_ = deploy_vx_;
            command_tracks(0.0);
            command_legs(leg_deploy_velocity_);

            if (update_leg_blocked_detector(true)) {
                enter_auto_state(State::kAutoDash, "rear leg deployed to end-stop");
            } else if (state_ticks_ >= leg_timeout_ticks_) {
                latch_fault("Auto climb DEPLOY timeout waiting for rear leg end-stop");
            }
            break;

        case State::kAutoDash:
            *state_output_ = 30.0;
            *override_vx_ = dash_vx_;
            command_tracks(track_velocity_);
            // Actively hold rear leg deployed while dashing onto the step so tail does not drop.
            command_legs(0.0);

            if (state_ticks_ >= dash_min_ticks_ && *pitch_imu_ <= leveled_pitch_rad_) {
                if (++pitch_confirm_count_ >= pitch_confirm_ticks_)
                    enter_auto_state(State::kAutoRetract, "chassis leveled on step");
            } else {
                pitch_confirm_count_ = 0;
            }
            if (state_ticks_ >= dash_timeout_ticks_)
                enter_auto_state(State::kAutoRetract, "DASH timeout -> retracting rear leg");
            break;

        case State::kAutoRetract:
            *state_output_ = 40.0;
            *override_vx_ = retract_vx_;
            command_tracks(kNaN);
            command_legs(-leg_retract_velocity_);

            if (update_leg_blocked_detector(true)) {
                enter_auto_state(State::kAutoDone, "rear leg retracted to end-stop");
            } else if (state_ticks_ >= leg_timeout_ticks_) {
                latch_fault("Auto climb RETRACT timeout waiting for rear leg end-stop");
            }
            break;

        default: break;
        }
    }

    static const char* state_name(State s) {
        switch (s) {
        case State::kIdle: return "IDLE";
        case State::kManual: return "MANUAL";
        case State::kAutoApproach: return "AUTO_APPROACH";
        case State::kAutoDeploy: return "AUTO_DEPLOY";
        case State::kAutoDash: return "AUTO_DASH";
        case State::kAutoRetract: return "AUTO_RETRACT";
        case State::kAutoDone: return "AUTO_DONE";
        }
        return "UNKNOWN";
    }

    void reset_auto_timers() {
        state_ticks_ = 0;
        pitch_confirm_count_ = 0;
        leg_blocked_ticks_ = 0;
    }

    void reset_state() {
        state_ = State::kIdle;
        fault_latched_ = false;
        manual_armed_ = false;
        manual_warned_ = false;
        auto_entry_warned_ = false;
        auto_disabled_warned_ = false;
        manual_blocked_dir_ = 0;
        reset_auto_timers();
        *state_output_ = 0.0;
        *leg_blocked_output_ = false;
        *fault_output_ = false;
    }

    void reset_outputs() {
        for (auto& motor : tracks_)
            *motor.control_velocity = kNaN;
        for (auto& motor : legs_)
            *motor.control_velocity = kNaN;
        *override_vx_ = kNaN;
    }

    void latch_fault(const char* reason, double value = kNaN) {
        fault_latched_ = true;
        *state_output_ = -1.0;
        *fault_output_ = true;
        *leg_blocked_output_ = false;
        reset_outputs();
        if (std::isfinite(value)) {
            RCLCPP_ERROR(
                get_logger(), "[climber] %s (value=%.4f); latching fault until SC=UP or SA=DOWN",
                reason, value);
        } else {
            RCLCPP_ERROR(
                get_logger(), "[climber] %s; latching fault until SC=UP or SA=DOWN", reason);
        }
    }

    const bool enable_track_drive_;
    const bool enable_rear_leg_drive_;
    const bool enable_auto_climb_;
    const double track_velocity_;
    const double leg_deploy_velocity_;
    const double leg_retract_velocity_;
    const double track_sync_gain_;
    const double leg_sync_gain_;
    const bool hold_leg_on_stop_;
    const double max_track_overspeed_;
    const double max_leg_overspeed_;
    const double leg_blocked_torque_;
    const double leg_blocked_velocity_;
    const int leg_blocked_confirm_ticks_;
    const double approach_pitch_rad_;
    const double leveled_pitch_rad_;
    const int pitch_confirm_ticks_;
    const double approach_vx_;
    const double deploy_vx_;
    const double dash_vx_;
    const double retract_vx_;
    const int approach_timeout_ticks_;
    const int leg_timeout_ticks_;
    const int dash_min_ticks_;
    const int dash_timeout_ticks_;

    InputInterface<bool> enable_flag_;
    InputInterface<rmcs_msgs::Switch> switch_sc_;
    InputInterface<rmcs_msgs::Switch> switch_sb_;
    InputInterface<rmcs_msgs::Switch> switch_sd_;
    InputInterface<double> pitch_imu_;
    InputInterface<double> roll_imu_;

    MotorPair tracks_;
    MotorPair legs_;

    OutputInterface<double> override_vx_;
    OutputInterface<double> state_output_;
    OutputInterface<bool> leg_blocked_output_;
    OutputInterface<bool> fault_output_;

    State state_ = State::kIdle;
    rmcs_msgs::Switch prev_sc_ = rmcs_msgs::Switch::UNKNOWN;
    bool fault_latched_ = false;
    bool manual_armed_ = false;
    bool manual_warned_ = false;
    bool auto_entry_warned_ = false;
    bool auto_disabled_warned_ = false;
    int manual_blocked_dir_ = 0;
    int state_ticks_ = 0;
    int pitch_confirm_count_ = 0;
    int leg_blocked_ticks_ = 0;
};

} // namespace rmcs_core::controller::chassis

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::chassis::HeavyArmorClimberController, rmcs_executor::Component)
