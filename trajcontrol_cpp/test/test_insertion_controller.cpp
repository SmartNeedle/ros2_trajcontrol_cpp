#include <gtest/gtest.h>

#include "reference_data.hpp"
#include "trajcontrol_cpp/insertion_controller.hpp"

using namespace trajcontrol_cpp;

namespace
{
InsertionController makeController()
{
  InsertionOptions options;
  options.horizon = reference::kHorizon;
  options.insertion_step = reference::kInsertionStep;
  InsertionController controller(loadJacobianCsv(JACOBIAN_INITIAL_CSV), options);
  controller.setPlan(Vector3(reference::kTarget), Vector3(reference::kEntry));
  return controller;
}
}  // namespace

TEST(InsertionController, Plan)
{
  const auto controller = makeController();
  // The path is at the target's x and z, from the skin entry's depth
  EXPECT_TRUE(controller.skinEntry().isApprox(Vector3(2.0, 15.0, -1.5)));
  EXPECT_EQ(controller.totalSteps(), reference::kTotalSteps);
  EXPECT_TRUE(controller.lineUpCommand(Vector3(10, 3, 10)).isApprox(Vector3(2.0, 3.0, -1.5)));
  EXPECT_TRUE(controller.advanceCommand().isApprox(Vector3(2.0, 15.0, -1.5)));
}

TEST(InsertionController, MatchesPythonController)
{
  auto controller = makeController();
  for (size_t i = 0; i < reference::kSteps.size(); ++i) {
    const auto & row = reference::kSteps[i];
    const Vector3 robot(row[0], row[1], row[2]);
    Vector5 tip;
    tip << row[3], row[4], row[5], row[6], row[7];
    const StepCommand command = controller.nextStep(robot, tip);
    EXPECT_EQ(command.step, static_cast<int>(i) + 1);
    // 1e-5 mm: where the cost is nearly flat along one axis (steps 3 and 4, with z at its
    // limit), SLSQP stops up to ~3e-6 mm from the exact optimum that this solver returns
    for (int axis = 0; axis < 3; ++axis) {
      EXPECT_NEAR(command.command(axis), row[23 + axis], 1e-5) << "step " << i + 1 << " axis " << axis;
    }
    // Straight first step, corrected steps while there are steps left, then no correction
    const int left = reference::kTotalSteps - command.step;
    EXPECT_EQ(command.corrected, command.step > 1 && left > 0) << "step " << i + 1;
  }
}

TEST(InsertionController, Saturation)
{
  auto controller = makeController();
  bool saw_saturation = false;
  for (const auto & row : reference::kSteps) {
    Vector5 tip;
    tip << row[3], row[4], row[5], row[6], row[7];
    const auto command = controller.nextStep(Vector3(row[0], row[1], row[2]), tip);
    // Corrections stay within 6 mm of the skin entry
    EXPECT_LE(std::abs(command.command.x() - 2.0), 6.0 + 1e-9);
    EXPECT_LE(std::abs(command.command.z() + 1.5), 6.0 + 1e-9);
    saw_saturation = saw_saturation || command.saturated_vertical;
  }
  EXPECT_TRUE(saw_saturation);  // the reference sequence reaches the vertical limit
}

TEST(InsertionController, FinalStep)
{
  const auto controller = makeController();
  Vector5 tip = Vector5::Zero();
  tip(1) = 60.0 - 5.0 - 0.5;  // within one step plus the move tolerance of the target depth
  EXPECT_TRUE(controller.isFinalStep(tip));
  tip(1) -= 0.01;
  EXPECT_FALSE(controller.isFinalStep(tip));
}

TEST(InsertionController, MovedTarget)
{
  // Three steps of the reference insertion, then the same next step with and without a moved target
  auto controller = makeController();
  for (size_t i = 0; i < 3; ++i) {
    const auto & row = reference::kSteps[i];
    Vector5 tip;
    tip << row[3], row[4], row[5], row[6], row[7];
    controller.nextStep(Vector3(row[0], row[1], row[2]), tip);
  }
  const auto & row = reference::kSteps[3];
  const Vector3 robot(row[0], row[1], row[2]);
  Vector5 tip;
  tip << row[3], row[4], row[5], row[6], row[7];
  const Vector3 entry = controller.skinEntry();

  auto unchanged = controller;
  const StepCommand same = unchanged.nextStep(robot, tip);
  for (const Vector3 & offset : {Vector3(2.0, 0.0, 0.0), Vector3(-2.0, 0.0, 0.0), Vector3(0.0, 0.0, 2.0), Vector3(0.0, 0.0, -2.0)}) {
    auto moved = controller;
    moved.setTarget(controller.target() + offset);
    EXPECT_TRUE(moved.skinEntry().isApprox(entry));  // the needle pivots at the same place
    EXPECT_EQ(moved.totalSteps(), controller.totalSteps());  // same depth
    const StepCommand step = moved.nextStep(robot, tip);
    ASSERT_TRUE(step.prediction && same.prediction);
    // The predicted final tip moves toward the new target
    const Vector3 shift = step.prediction->tip.back().head<3>() - same.prediction->tip.back().head<3>();
    EXPECT_GT(shift.dot(offset), 0.0) << "offset " << offset.transpose();
    EXPECT_TRUE(step.tip_error.head<3>().isApprox(tip.head<3>() - (controller.target() + offset)));
  }
}

TEST(InsertionController, MovedTargetDepth)
{
  auto controller = makeController();
  Vector5 tip;
  tip << reference::kSteps[0][3], reference::kSteps[0][4], reference::kSteps[0][5], reference::kSteps[0][6],
    reference::kSteps[0][7];
  controller.nextStep(Vector3(reference::kSteps[0][0], reference::kSteps[0][1], reference::kSteps[0][2]), tip);
  const double step = reference::kInsertionStep;

  // Deeper: more steps; shallower but past the insertion so far: fewer
  controller.setTarget(controller.target() + Vector3(0.0, 2.0 * step, 0.0));
  EXPECT_EQ(controller.totalSteps(), reference::kTotalSteps + 2);
  controller.setTarget(Vector3(controller.target().x(), controller.insertedDepth() + 0.5 * step, controller.target().z()));
  EXPECT_EQ(controller.totalSteps(), 2);  // ceil((1 + 0.5) steps from the skin entry)
  // Not deeper than the insertion so far: refused, and the target is kept
  const Vector3 kept = controller.target();
  EXPECT_THROW(controller.setTarget(Vector3(kept.x(), controller.insertedDepth(), kept.z())), std::invalid_argument);
  EXPECT_TRUE(controller.target().isApprox(kept));
}
