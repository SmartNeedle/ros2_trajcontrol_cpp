#include "trajcontrol_cpp/insertion_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <cstdio>
#include <string>

namespace trajcontrol_cpp
{

InsertionController::InsertionController(const Jacobian & initial_jacobian, const InsertionOptions & options)
: options_(options), estimator_(initial_jacobian, options.alpha)
{
  if (options.horizon < 1 || options.insertion_step <= 0.0 || options.safe_limit < 0.0) {
    throw std::invalid_argument("InsertionController: horizon >= 1, insertion_step > 0 and safe_limit >= 0 are required");
  }
}

void InsertionController::setPlan(const Vector3 & target, const Vector3 & entry)
{
  target_ = target;
  // The needle path is the straight line at the target's x and z; the entry gives only the depth
  skin_entry_ = Vector3(target.x(), entry.y(), target.z());
  total_steps_ = static_cast<int>(std::ceil((target_.y() - skin_entry_.y()) / options_.insertion_step));
  step_ = 0;
  inserted_depth_ = skin_entry_.y();
  has_plan_ = true;
}

void InsertionController::setTarget(const Vector3 & target)
{
  if (!has_plan_) {
    throw std::logic_error("InsertionController::setTarget: no plan");
  }
  if (target.y() <= insertedDepth()) {
    char depth[32];
    std::snprintf(depth, sizeof(depth), "%.1f", insertedDepth());
    throw std::invalid_argument(std::string("the target must be deeper than the insertion so far (") + depth +
      " mm): the steps cannot pull the needle back");
  }
  target_ = target;
  total_steps_ = std::max(step_, static_cast<int>(std::ceil((target_.y() - skin_entry_.y()) / options_.insertion_step)));
}

double InsertionController::insertedDepth() const
{
  return inserted_depth_;
}

Vector3 InsertionController::lineUpCommand(const Vector3 & robot) const
{
  return Vector3(skin_entry_.x(), robot.y(), skin_entry_.z());
}

Vector3 InsertionController::advanceCommand() const
{
  return skin_entry_;
}

Vector5 InsertionController::goal() const
{
  Vector5 goal;
  goal << target_, 0.0, 0.0;
  return goal;
}

StepCommand InsertionController::nextStep(const Vector3 & robot, const Vector5 & tip)
{
  if (!has_plan_) {
    throw std::logic_error("InsertionController::nextStep: no plan");
  }
  StepCommand result;
  result.step = ++step_;
  result.robot = robot;
  result.tip = tip;
  result.tip_error = tip - goal();
  result.jacobian = estimator_.update(robot, tip);

  const int horizon = std::min(options_.horizon, total_steps_ - step_);
  const double step_depth = std::min(target_.y(), skin_entry_.y() + options_.insertion_step * step_);
  const double limit = options_.safe_limit;

  if (step_ == 1) {
    // First step: a straight push from the skin entry
    result.command = skin_entry_ + Vector3(0.0, options_.insertion_step, 0.0);
  } else if (horizon > 0) {
    const Vector2 lower(skin_entry_.x() - limit, skin_entry_.z() - limit);
    const Vector2 upper(skin_entry_.x() + limit, skin_entry_.z() + limit);
    result.prediction = solveStep(
      result.jacobian, tip, robot, goal(), horizon, options_.insertion_step, lower, upper, options_.controller);
    const Vector2 & u = result.prediction->robot.front();
    result.command = Vector3(u.x(), step_depth, u.y());
    // As the original: kept to be safe, though the bounds already hold the solution in the limits
    result.command.x() = std::clamp(result.command.x(), skin_entry_.x() - limit, skin_entry_.x() + limit);
    result.command.z() = std::clamp(result.command.z(), skin_entry_.z() - limit, skin_entry_.z() + limit);
    result.corrected = true;
  } else {
    // Last steps: no correction
    result.command = Vector3(robot.x(), step_depth, robot.z());
  }

  inserted_depth_ = result.command.y();
  result.saturated_horizontal = std::abs(std::abs(result.command.x() - skin_entry_.x()) - limit) < 1e-9;
  result.saturated_vertical = std::abs(std::abs(result.command.z() - skin_entry_.z()) - limit) < 1e-9;
  return result;
}

bool InsertionController::isFinalStep(const Vector5 & tip_before_step) const
{
  return (target_.y() - tip_before_step(1)) <= (options_.insertion_step + options_.move_tolerance);
}

void InsertionController::reset()
{
  estimator_.reset();
  has_plan_ = false;
  target_ = skin_entry_ = Vector3::Zero();
  total_steps_ = 0;
  step_ = 0;
  inserted_depth_ = 0.0;
}

}  // namespace trajcontrol_cpp
