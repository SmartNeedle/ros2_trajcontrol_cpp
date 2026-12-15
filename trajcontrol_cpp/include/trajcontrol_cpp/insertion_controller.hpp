// Insertion plan and step logic. No ROS.
#pragma once

#include <optional>
#include <vector>

#include "trajcontrol_cpp/jacobian_estimator.hpp"
#include "trajcontrol_cpp/step_controller.hpp"
#include "trajcontrol_cpp/types.hpp"

namespace trajcontrol_cpp
{

struct InsertionOptions
{
  int horizon = 8;               // steps the controller looks ahead
  double insertion_step = 5.0;   // [mm]
  double safe_limit = 6.0;       // maximum lateral correction around the skin entry [mm]
  double move_tolerance = 0.5;   // robot position tolerance of a move [mm] (GALIL_ERR)
  double alpha = 0.65;           // Jacobian update gain
  StepControllerOptions controller;
};

struct StepCommand
{
  int step = 0;                  // this step's number, from 1
  Vector3 robot = Vector3::Zero();  // robot position before the step [mm]
  Vector5 tip = Vector5::Zero();    // tip before the step [mm, rad]
  Vector5 tip_error = Vector5::Zero();  // tip - goal
  Jacobian jacobian = Jacobian::Zero();  // after the update with this step's measurements
  Vector3 command = Vector3::Zero();     // robot position to move to [mm]
  bool corrected = false;        // false for the straight first step and the last steps
  bool saturated_horizontal = false;
  bool saturated_vertical = false;
  std::optional<StepPrediction> prediction;  // when corrected
};

// The insertion as controller_mpc.py and planning.py in the original trajcontrol run it, in the
// robot's frame [mm]:
//   1. setPlan(): the target, and the skin entry, whose depth (y) is where the tissue starts.
//      The needle path is the straight line at the target's x and z.
//   2. lineUpCommand(): move to the target's x and z without inserting.
//   3. advanceCommand(): insert until the tip is at the skin entry.
//   4. nextStep() for each insertion step: update the Jacobian with the robot position and tip,
//      then command the next step: a straight push first, then insertion_step deeper with the
//      lateral correction from solveStep(), and no correction for the last steps.
//   5. isFinalStep() after each step: stop when the tip is within one step of the target depth.
// setTarget() moves the target during the insertion (e.g. to follow tissue motion): the next steps
// aim for it, from the same skin entry.
class InsertionController
{
public:
  InsertionController(const Jacobian & initial_jacobian, const InsertionOptions & options);

  void setPlan(const Vector3 & target, const Vector3 & entry);

  // A new target once the plan is set: the next steps' corrections aim for it, and the number of steps
  // follows its depth. The skin entry stays: the needle pivots there, and the safe limit is around it.
  // Throws std::invalid_argument if the target is not deeper than the insertion already is (the steps
  // would pull the needle back).
  void setTarget(const Vector3 & target);
  double insertedDepth() const;  // depth of the last step command, the skin entry before any [mm]
  bool hasPlan() const {return has_plan_;}
  const Vector3 & target() const {return target_;}
  const Vector3 & skinEntry() const {return skin_entry_;}
  int totalSteps() const {return total_steps_;}
  int step() const {return step_;}
  const InsertionOptions & options() const {return options_;}

  Vector3 lineUpCommand(const Vector3 & robot) const;
  Vector3 advanceCommand() const;

  StepCommand nextStep(const Vector3 & robot, const Vector5 & tip);

  // After a step: the tip measured before it is within one step (plus the move tolerance) of the
  // target depth. As the original, this uses the tip from before the step.
  bool isFinalStep(const Vector5 & tip_before_step) const;

  Vector5 goal() const;  // target with angles 0

  // Back to no plan and the initial Jacobian
  void reset();

private:
  InsertionOptions options_;
  JacobianEstimator estimator_;
  bool has_plan_ = false;
  Vector3 target_ = Vector3::Zero();
  Vector3 skin_entry_ = Vector3::Zero();
  int total_steps_ = 0;
  int step_ = 0;
  double inserted_depth_ = 0.0;  // the depth of the last step command [mm]
};

}  // namespace trajcontrol_cpp
