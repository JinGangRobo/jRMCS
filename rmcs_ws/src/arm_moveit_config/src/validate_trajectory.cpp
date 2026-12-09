#include <algorithm>
#include <cmath>
#include <moveit/kinematic_constraints/kinematic_constraint.hpp>
#include <moveit/planning_interface/planning_response_adapter.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <pluginlib/class_loader.hpp>
#include <string>
#include <vector>

namespace arm_moveit_config {
namespace {

constexpr double kRevoluteStepRad = 0.01;
constexpr double kPrismaticStepM = 0.001;
constexpr double kJointLimitTolerance = 1e-9;
constexpr int kMaxSegmentSamples = 4096;

struct JointSegment {
  int variable_index;
  double origin;
  double linear;
  double quadratic;
  double cubic;

  double Position(double fraction) const {
    return origin +
           fraction * (linear + fraction * (quadratic + fraction * cubic));
  }

  double MaxDerivative() const {
    // The quadratic Bezier derivative stays within the convex hull of its
    // controls.
    return std::max({std::abs(linear), std::abs(linear + quadratic),
                     std::abs(linear + 2.0 * quadratic + 3.0 * cubic)});
  }

  bool RespectsLimits(const moveit::core::VariableBounds& bounds) const {
    const auto inside = [&](double fraction) {
      if (fraction < 0.0 || fraction > 1.0) {
        return true;
      }
      const double position = Position(fraction);
      return std::isfinite(position) &&
             (!bounds.position_bounded_ ||
              (position >= bounds.min_position_ - kJointLimitTolerance &&
               position <= bounds.max_position_ + kJointLimitTolerance));
    };
    if (!inside(0.0) || !inside(1.0)) {
      return false;
    }
    if (std::abs(cubic) <= 1e-15) {
      return std::abs(quadratic) <= 1e-15 ||
             inside(-linear / (2.0 * quadratic));
    }
    const double discriminant = quadratic * quadratic - 3.0 * cubic * linear;
    if (discriminant < 0.0) {
      return true;
    }
    const double root = std::sqrt(discriminant);
    return inside((-quadratic + root) / (3.0 * cubic)) &&
           inside((-quadratic - root) / (3.0 * cubic));
  }
};

bool ValidateInterpolation(const planning_scene::PlanningScene& scene,
                           const robot_trajectory::RobotTrajectory& trajectory,
                           const moveit_msgs::msg::Constraints& constraints,
                           const rclcpp::Logger& logger) {
  const auto* group = trajectory.getGroup();
  if (!group || trajectory.empty()) {
    return false;
  }
  kinematic_constraints::KinematicConstraintSet path_constraints(
      scene.getRobotModel());
  if (!path_constraints.add(constraints, scene.getTransforms())) {
    return false;
  }

  moveit::core::RobotState sample(trajectory.getFirstWayPoint());
  std::vector<JointSegment> segments;
  segments.reserve(group->getActiveVariableCount());

  for (std::size_t i = 0; i < trajectory.getWayPointCount(); ++i) {
    const double duration = trajectory.getWayPointDurationFromPrevious(i);
    const auto& next = trajectory.getWayPoint(i);
    if (!std::isfinite(duration) ||
        (i == 0 ? duration != 0.0 : duration <= 0.0) ||
        !next.satisfiesBounds(group, kJointLimitTolerance)) {
      RCLCPP_WARN(logger,
                  "Invalid joint limits or time at trajectory waypoint %zu", i);
      return false;
    }
    if (i == 0) {
      for (const auto* joint : group->getActiveJointModels()) {
        if (!std::isfinite(
                next.getVariablePosition(joint->getFirstVariableIndex()))) {
          return false;
        }
      }
      continue;
    }

    const auto& previous = trajectory.getWayPoint(i - 1);
    const bool cubic = previous.hasVelocities() && next.hasVelocities();
    segments.clear();
    double intervals = 2.0;
    for (const auto* joint : group->getActiveJointModels()) {
      if (joint->getVariableCount() != 1) {
        return false;
      }
      const int index = joint->getFirstVariableIndex();
      const double start = previous.getVariablePosition(index);
      const double delta = next.getVariablePosition(index) - start;
      const double v0 =
          cubic ? previous.getVariableVelocity(index) * duration : delta;
      const double v1 =
          cubic ? next.getVariableVelocity(index) * duration : delta;
      // Match the position interpolation in jRMCS TrajectoryTarget.
      const JointSegment segment{index, start, v0, 3.0 * delta - 2.0 * v0 - v1,
                                 v0 + v1 - 2.0 * delta};
      if (!segment.RespectsLimits(joint->getVariableBounds().front())) {
        RCLCPP_WARN(logger,
                    "Interpolated joint %s violates limits in segment %zu",
                    joint->getName().c_str(), i - 1);
        return false;
      }
      const double step =
          joint->getType() == moveit::core::JointModel::PRISMATIC
              ? kPrismaticStepM
              : kRevoluteStepRad;
      intervals =
          std::max(intervals, std::ceil(segment.MaxDerivative() / step));
      segments.push_back(segment);
    }
    if (intervals > kMaxSegmentSamples) {
      RCLCPP_WARN(logger, "Segment %zu exceeds interpolation validation budget",
                  i - 1);
      return false;
    }

    const int sample_count = static_cast<int>(intervals);
    sample = previous;
    for (int j = 1; j < sample_count; ++j) {
      for (const auto& segment : segments) {
        sample.setVariablePosition(
            segment.variable_index,
            segment.Position(static_cast<double>(j) / sample_count));
      }
      sample.update();
      if (!scene.isStateValid(sample, path_constraints, group->getName())) {
        RCLCPP_WARN(logger,
                    "Invalid interpolated state in segment %zu, sample %d/%d",
                    i - 1, j, sample_count);
        return false;
      }
    }
  }
  return true;
}

}  // namespace

class ValidateTrajectory final
    : public planning_interface::PlanningResponseAdapter {
 public:
  void initialize(const rclcpp::Node::SharedPtr& node,
                  const std::string& parameter_namespace) override {
    logger_ = node->get_logger().get_child("validate_jgarm_trajectory");
    validator_ = loader_.createSharedInstance(
        "default_planning_response_adapters/ValidateSolution");
    validator_->initialize(node, parameter_namespace);
  }

  std::string getDescription() const override { return "ValidateTrajectory"; }

  void adapt(const planning_scene::PlanningSceneConstPtr& scene,
             const planning_interface::MotionPlanRequest& request,
             planning_interface::MotionPlanResponse& response) const override {
    using moveit_msgs::msg::MoveItErrorCodes;
    if (response.error_code.val != MoveItErrorCodes::SUCCESS) {
      return;
    }

    auto validation_request = request;
    auto& constraints = validation_request.path_constraints;
    if (request.planner_id == "CIRC" &&
        constraints.position_constraints.size() == 1 &&
        (constraints.name == "center" || constraints.name == "interim")) {
      // Pilz uses this position to define the arc geometry.
      constraints.position_constraints.clear();
    }

    if (!response.trajectory ||
        !ValidateInterpolation(*scene, *response.trajectory, constraints,
                               logger_)) {
      response.error_code.val = MoveItErrorCodes::INVALID_MOTION_PLAN;
      response.trajectory.reset();
      return;
    }
    validator_->adapt(scene, validation_request, response);
  }

 private:
  rclcpp::Logger logger_ = rclcpp::get_logger("validate_jgarm_trajectory");
  pluginlib::ClassLoader<planning_interface::PlanningResponseAdapter> loader_{
      "moveit_core", "planning_interface::PlanningResponseAdapter"};
  planning_interface::PlanningResponseAdapterPtr validator_;
};

}  // namespace arm_moveit_config

PLUGINLIB_EXPORT_CLASS(arm_moveit_config::ValidateTrajectory,
                       planning_interface::PlanningResponseAdapter)
