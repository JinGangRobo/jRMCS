#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <limits>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>

#include "controller/arm/arm_kinematics.hpp"
#include "controller/arm/seven_dof_ik/adaptive_hybrid_ik.hpp"

namespace arm_moveit_config {
namespace {

namespace arm = rmcs_core::controller::arm;
using ErrorCode = moveit_msgs::msg::MoveItErrorCodes;
using Pose = geometry_msgs::msg::Pose;
using Options = kinematics::KinematicsQueryOptions;
using Clock = std::chrono::steady_clock;

constexpr std::size_t kJointCount = 7;
constexpr double kMillimetersPerMeter = 1000.0;
constexpr double kJointLimitTolerance = 1e-9;
constexpr double kLocalPositionStepMm = 5.0;
constexpr double kLocalRotationStepRad = 0.035;
constexpr double kLocalJointStepRad = 0.075;

arm::Pose ToSolverPose(const Eigen::Isometry3d& transform) {
    arm::Pose pose{};
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col)
            pose.r.m[row][col] = transform.linear()(row, col);
    const auto p = transform.translation() * kMillimetersPerMeter;
    pose.p = {p.x(), p.y(), p.z()};
    return pose;
}

Eigen::Isometry3d ToTransform(const arm::Pose& pose) {
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col)
            transform.linear()(row, col) = pose.r.m[row][col];
    transform.translation() = Eigen::Vector3d(pose.p.x, pose.p.y, pose.p.z) / kMillimetersPerMeter;
    return transform;
}

Pose ToMessage(const Eigen::Isometry3d& transform) {
    Pose pose;
    pose.position.x = transform.translation().x();
    pose.position.y = transform.translation().y();
    pose.position.z = transform.translation().z();
    const Eigen::Quaterniond rotation(transform.linear());
    pose.orientation.x = rotation.x();
    pose.orientation.y = rotation.y();
    pose.orientation.z = rotation.z();
    pose.orientation.w = rotation.w();
    return pose;
}

} // namespace

class JGarmKinematics final : public kinematics::KinematicsBase {
public:
    bool initialize(
        const rclcpp::Node::SharedPtr& node, const moveit::core::RobotModel& model,
        const std::string& group_name, const std::string& base_frame,
        const std::vector<std::string>& tip_frames, double search_discretization) override {
        const auto* group = model.getJointModelGroup(group_name);
        if (!group || group_name != "JGarm" || !group->isChain()
            || group->getActiveJointModelNames() != joint_names_ || tip_frames.size() != 1
            || (tip_frames.front() != "tcp" && tip_frames.front() != "Link7")
            || !model.hasLinkModel("base_link") || !model.hasLinkModel("tcp"))
            return false;

        storeValues(model, group_name, base_frame, tip_frames, search_discretization);
        if (getBaseFrame() != "base_link" && getBaseFrame() != model.getModelFrame())
            return false;
        if (!std::isfinite(search_discretization) || search_discretization <= 0.0)
            return false;
        psi_step_ = search_discretization;
        const auto parameter = "robot_description_kinematics." + group_name + ".max_joint_step_rad";
        max_joint_step_rad_ = node->has_parameter(parameter)
                                ? node->get_parameter(parameter).as_double()
                                : node->declare_parameter<double>(parameter, 0.0);
        if (!std::isfinite(max_joint_step_rad_) || max_joint_step_rad_ < 0.0)
            return false;

        for (std::size_t i = 0; i < kJointCount; ++i) {
            const auto& bounds = model.getVariableBounds(joint_names_[i]);
            if (!bounds.position_bounded_ || !std::isfinite(bounds.min_position_)
                || !std::isfinite(bounds.max_position_)
                || bounds.min_position_ >= bounds.max_position_)
                return false;
            config_.joint.lower_rad[i] = bounds.min_position_;
            config_.joint.upper_rad[i] = bounds.max_position_;
        }

        const moveit::core::RobotModelConstPtr borrowed_model(&model, [](const auto*) {});
        moveit::core::RobotState state(borrowed_model);
        state.setToDefaultValues();
        const auto* tcp = model.getLinkModel("tcp");
        if (!tcp->getParentLinkModel()
            || tcp->getParentJointModel()->getType() != moveit::core::JointModel::FIXED
            || tcp->getParentLinkModel()->getName() != "Link7")
            return false;
        base_from_arm_ = getBaseFrame() == "base_link" ? Eigen::Isometry3d::Identity()
                                                       : state.getGlobalLinkTransform("base_link");
        link7_from_tcp_ =
            state.getGlobalLinkTransform("Link7").inverse() * state.getGlobalLinkTransform("tcp");
        link7_from_tip_ =
            tip_frames.front() == "tcp" ? link7_from_tcp_ : Eigen::Isometry3d::Identity();

        constexpr arm::Vec7 kCheck{{0.10, -0.65, -0.15, 0.85, -0.15, 0.10, 0.15}};
        state.setJointGroupPositions(group, kCheck.v);
        state.update();
        const auto expected = ToTransform(arm::forward_kinematics(kCheck, config_));
        const auto model_link7 = state.getGlobalLinkTransform("base_link").inverse()
                               * state.getGlobalLinkTransform("Link7");
        if (!expected.isApprox(model_link7, 1e-6)) {
            RCLCPP_ERROR(node->get_logger(), "JGarm analytic FK does not match the URDF Link7");
            return false;
        }
        RCLCPP_INFO(
            node->get_logger(), "JGarm analytic/AdaptiveHybrid IK loaded for %s",
            tip_frames.front().c_str());
        return true;
    }

    const std::vector<std::string>& getJointNames() const override { return joint_names_; }
    const std::vector<std::string>& getLinkNames() const override { return getTipFrames(); }

    bool getPositionFK(
        const std::vector<std::string>& links, const std::vector<double>& joints,
        std::vector<Pose>& poses) const override {
        poses.clear();
        if (joints.size() != kJointCount
            || !std::all_of(
                joints.begin(), joints.end(), [](double q) { return std::isfinite(q); }))
            return false;
        arm::Vec7 q{};
        std::copy(joints.begin(), joints.end(), q.v);
        const auto link7 = base_from_arm_ * ToTransform(arm::forward_kinematics(q, config_));
        for (const auto& link : links) {
            if (link != "Link7" && link != "tcp") {
                poses.clear();
                return false;
            }
            poses.push_back(ToMessage(link == "tcp" ? link7 * link7_from_tcp_ : link7));
        }
        return true;
    }

    bool getPositionIK(
        const Pose& pose, const std::vector<double>& seed, std::vector<double>& solution,
        ErrorCode& error, const Options&) const override {
        return Solve(pose, seed, getDefaultTimeout(), {}, {}, false, solution, error);
    }

    bool searchPositionIK(
        const Pose& pose, const std::vector<double>& seed, double timeout,
        std::vector<double>& solution, ErrorCode& error, const Options& options) const override {
        return searchPositionIK(pose, seed, timeout, {}, solution, {}, error, options);
    }

    bool searchPositionIK(
        const Pose& pose, const std::vector<double>& seed, double timeout,
        const std::vector<double>& limits, std::vector<double>& solution, ErrorCode& error,
        const Options& options) const override {
        return searchPositionIK(pose, seed, timeout, limits, solution, {}, error, options);
    }

    bool searchPositionIK(
        const Pose& pose, const std::vector<double>& seed, double timeout,
        std::vector<double>& solution, const IKCallbackFn& callback, ErrorCode& error,
        const Options& options) const override {
        return searchPositionIK(pose, seed, timeout, {}, solution, callback, error, options);
    }

    bool searchPositionIK(
        const Pose& pose, const std::vector<double>& seed, double timeout,
        const std::vector<double>& limits, std::vector<double>& solution,
        const IKCallbackFn& callback, ErrorCode& error, const Options& options) const override {
        return Solve(
            pose, seed, timeout, limits, callback, !options.lock_redundant_joints, solution, error);
    }

private:
    bool Solve(
        const Pose& pose, const std::vector<double>& seed, double timeout,
        const std::vector<double>& limits, const IKCallbackFn& callback, bool search_redundancy,
        std::vector<double>& solution, ErrorCode& error) const {
        solution.clear();
        error.val = ErrorCode::NO_IK_SOLUTION;
        timeout = timeout == 0.0 ? getDefaultTimeout() : timeout;
        if (!std::isfinite(timeout) || timeout < 0.0 || seed.size() != kJointCount
            || (!limits.empty() && limits.size() != kJointCount))
            return false;
        const auto start = Clock::now();
        const auto timed_out = [start, timeout] {
            return std::chrono::duration<double>(Clock::now() - start).count() >= timeout;
        };

        const Eigen::Vector3d position(pose.position.x, pose.position.y, pose.position.z);
        const Eigen::Quaterniond rotation(
            pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
        const double norm = rotation.norm();
        if (!position.allFinite() || !rotation.coeffs().allFinite() || !std::isfinite(norm)
            || norm < 1e-9)
            return false;
        Eigen::Isometry3d goal = Eigen::Isometry3d::Identity();
        goal.translation() = position;
        goal.linear() = rotation.normalized().toRotationMatrix();

        arm::Vec7 q{};
        for (std::size_t i = 0; i < kJointCount; ++i) {
            if (!WithinBounds(seed[i], i)
                || (!limits.empty() && (!std::isfinite(limits[i]) || limits[i] < 0.0)))
                return false;
            q.v[i] = std::clamp(seed[i], config_.joint.lower_rad[i], config_.joint.upper_rad[i]);
        }

        const auto target =
            ToSolverPose(base_from_arm_.inverse() * goal * link7_from_tip_.inverse());
        const auto current = arm::forward_kinematics(q, config_);
        const bool local =
            arm::detail::norm(arm::detail::sub(target.p, current.p)) <= kLocalPositionStepMm
            && arm::detail::rotation_distance(current.r, target.r) <= kLocalRotationStepRad;
        double max_step = max_joint_step_rad_;
        if (local && (max_step == 0.0 || max_step > kLocalJointStepRad))
            max_step = kLocalJointStepRad;
        arm::Config solve_config = config_;
        if (max_step > 0.0) {
            for (std::size_t i = 0; i < kJointCount; ++i) {
                solve_config.joint.lower_rad[i] =
                    std::max(config_.joint.lower_rad[i], q.v[i] - max_step);
                solve_config.joint.upper_rad[i] =
                    std::min(config_.joint.upper_rad[i], q.v[i] + max_step);
            }
        }
        if (local) {
            const auto& robot = config_.robot;
            // Maximum shoulder-to-wrist distance occurs where these link vectors align.
            const double straight = std::atan2(
                arm::detail::dot(robot.p[3], arm::detail::cross(robot.h[3], robot.p[4])),
                arm::detail::dot(robot.p[3], robot.p[4]));
            if (q.v[3] <= straight)
                solve_config.joint.upper_rad[3] =
                    std::min(solve_config.joint.upper_rad[3], straight);
            else
                solve_config.joint.lower_rad[3] =
                    std::max(solve_config.joint.lower_rad[3], straight);
        }

        const auto accept = [&](arm::Vec7 candidate) {
            constexpr double kTcpToleranceM = 2e-5;
            if (timed_out())
                return false;
            for (std::size_t i = 0; i < kJointCount; ++i) {
                if (!WithinBounds(candidate.v[i], i))
                    return false;
                candidate.v[i] = std::clamp(
                    candidate.v[i], config_.joint.lower_rad[i], config_.joint.upper_rad[i]);
                const double step = std::abs(candidate.v[i] - seed[i]);
                if ((!limits.empty() && step > limits[i]) || (max_step > 0.0 && step > max_step))
                    return false;
            }
            const auto achieved = base_from_arm_
                                * ToTransform(arm::forward_kinematics(candidate, config_))
                                * link7_from_tip_;
            const double position_error = (achieved.translation() - position).norm();
            const double orientation_error =
                Eigen::AngleAxisd(goal.linear().transpose() * achieved.linear()).angle();
            if (!(position_error <= kTcpToleranceM)
                || !(orientation_error <= config_.tolerance.orientation_rad))
                return false;
            solution.assign(std::begin(candidate.v), std::end(candidate.v));
            error.val = ErrorCode::SUCCESS;
            if (callback)
                callback(pose, solution, error);
            if (error.val == ErrorCode::SUCCESS && !timed_out())
                return true;
            solution.clear();
            error.val = ErrorCode::NO_IK_SOLUTION;
            return false;
        };
        const auto exact = [&](const arm::IkResult& result) {
            return result.best_position_error_mm <= config_.tolerance.position_mm
                && result.best_orientation_error_rad <= config_.tolerance.orientation_rad;
        };

        if (local) {
            std::vector<double> best;
            double best_distance = std::numeric_limits<double>::infinity();
            double best_risk = std::numeric_limits<double>::infinity();
            double best_psi = 0.0;
            const auto consider = [&](const arm::Vec7& candidate) {
                const double distance =
                    arm::detail::weighted_command_distance_sq(candidate, q, config_);
                const double risk = arm::calculate_hybrid_score(candidate, q, config_);
                constexpr double kDistanceTie = 1e-10;
                if (distance > best_distance + kDistanceTie
                    || (std::abs(distance - best_distance) <= kDistanceTie && risk >= best_risk)
                    || !accept(candidate))
                    return false;
                best = solution;
                best_distance = distance;
                best_risk = risk;
                arm::detail::infer_current_psi(candidate, config_, best_psi);
                return true;
            };
            arm::IkResult result{};
            if (!timed_out() && arm::solve_dls(target, q, solve_config, result) && exact(result))
                consider(result.q_best);

            const auto evaluate = [&](double psi) {
                if (!timed_out())
                    arm::detail::solve_with_resolved_psi_filtered(
                        target, q, psi, true, solve_config, result, consider);
            };
            double seed_psi = 0.0;
            arm::detail::infer_current_psi(q, config_, seed_psi);
            evaluate(seed_psi);
            if (search_redundancy) {
                // Search a small neighbourhood at finer resolution than global IK.
                double target_psi = seed_psi;
                arm::detail::infer_transferred_psi(target, q, config_, target_psi);
                const double fine_step = psi_step_ / 8.0;
                for (double center : {seed_psi, target_psi, best_psi}) {
                    for (int i = -8; i <= 8 && !timed_out(); ++i)
                        evaluate(center + i * fine_step);
                }
                for (double offset = psi_step_ * 2;
                     best.empty() && offset <= std::numbers::pi && !timed_out();
                     offset += psi_step_) {
                    evaluate(seed_psi + offset);
                    evaluate(seed_psi - offset);
                }
                for (double step : {fine_step / 4.0, fine_step / 16.0}) {
                    const double center = best_psi;
                    for (int i = -4; !best.empty() && i <= 4 && !timed_out(); ++i)
                        evaluate(center + i * step);
                }
            }
            solution = std::move(best);
            error.val = !solution.empty() ? ErrorCode::SUCCESS
                      : timed_out()       ? ErrorCode::TIMED_OUT
                                          : ErrorCode::NO_IK_SOLUTION;
            return !solution.empty();
        }

        arm::IkResult result{};
        if (!timed_out() && arm::solve_adaptive_hybrid(target, q, solve_config, result)
            && exact(result) && accept(result.q_best))
            return true;
        // MoveIt runs outside the servo loop and can try the analytic route if local DLS fails.
        if (!timed_out() && result.adaptive_route == 1
            && arm::solve_hybrid(target, q, solve_config, result) && exact(result)
            && accept(result.q_best))
            return true;

        if (search_redundancy && !timed_out()) {
            double psi = 0.0;
            arm::detail::infer_current_psi(q, config_, psi);
            for (double offset = psi_step_; offset <= std::numbers::pi && !timed_out();
                 offset += psi_step_) {
                for (const double sign : {1.0, -1.0}) {
                    if (!timed_out()
                        && arm::solve(target, q, psi + sign * offset, true, solve_config, result)
                        && exact(result) && accept(result.q_best))
                        return true;
                }
            }
        }

        if (timed_out())
            error.val = ErrorCode::TIMED_OUT;
        return false;
    }

    bool WithinBounds(double position, std::size_t index) const {
        return std::isfinite(position)
            && position >= config_.joint.lower_rad[index] - kJointLimitTolerance
            && position <= config_.joint.upper_rad[index] + kJointLimitTolerance;
    }

    const std::vector<std::string> joint_names_{"joint1", "joint2", "joint3", "joint4",
                                                "joint5", "joint6", "joint7"};
    arm::Config config_ = arm::make_arm_config();
    Eigen::Isometry3d base_from_arm_ = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d link7_from_tcp_ = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d link7_from_tip_ = Eigen::Isometry3d::Identity();
    double psi_step_ = 0.0;
    double max_joint_step_rad_ = 0.0;
};

} // namespace arm_moveit_config

PLUGINLIB_EXPORT_CLASS(arm_moveit_config::JGarmKinematics, kinematics::KinematicsBase)
