// TrajcontrolController: needle insertion with lateral corrections from the shape-sensing needle, as a
// ros2_control controller of the SmartTemplate robot (ros2_smart_template_cpp).
//
// The C++ version of planning.py, estimator.py and controller_mpc.py of the original trajcontrol. The
// insertion runs one command at a time (in the original, keyboard presses; here, services that 3D Slicer
// or the command line call):
//   1. The target and skin entry arrive as points (any TF frame, e.g. world from Slicer).
//   2. ~/line_up:  move to the target's horizontal and vertical position, at the current insertion.
//   3. ~/advance:  insert until the needle tip is at the skin entry.
//   4. ~/step:     one insertion step, with a lateral correction from the needle tip (see
//                  InsertionController). Once the target depth is reached, the next ~/step records
//                  the final tip.
//   ~/reset:       start over (new plan, initial Jacobian).
// Every change is published on ~/status, with a preview of the next step's correction that is
// recomputed as the needle tip updates.
//
// The controller claims the position command interfaces of the robot's three joints and reads their
// position state interfaces. Only one controller can command a joint, so it is loaded inactive
// (trajcontrol.launch.py) and switched in when the insertion needs the robot, in place of the robot's
// position_controller (3D Slicer does this before Line Up, Advance and Step):
//   ros2 control switch_controllers --deactivate position_controller --activate trajcontrol
// Its services answer while it is inactive, but moves need it active.
//
// Realtime: update() only exchanges numbers with the rest through a realtime buffer and atomics. It
// writes the target of the current move, or holds the position the controller was activated at. The
// plan, the services, the MPC solve and watching the move run in the controller node's callbacks,
// outside the realtime loop.
//
// Subscribes:
//   target_topic, skin_entry_topic  (geometry_msgs/PointStamped)  - any frame in TF [m]
//   tip_topic                       (geometry_msgs/PoseStamped)   - from needle_tip_node, base_frame [m]
//   joint_states_topic              (sensor_msgs/JointState)      - robot position while inactive [m]
// Publishes:
//   ~/status                        (trajcontrol_cpp_interfaces/TrajectoryStatus)
// Services:
//   ~/line_up, ~/advance, ~/step, ~/reset  (std_srvs/Trigger)
// Interfaces:
//   <joint>/position command and state, for joints (robot x, y, z) [m]

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <controller_interface/controller_interface.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/exceptions.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <trajcontrol_cpp_interfaces/msg/trajectory_status.hpp>
#include <urdf/model.h>

#include "trajcontrol_cpp/insertion_controller.hpp"
#include "trajcontrol_cpp/jacobian_estimator.hpp"
#include "trajcontrol_cpp/tip_model.hpp"

namespace trajcontrol_cpp
{

using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;
using Trigger = std_srvs::srv::Trigger;
using TrajectoryStatus = trajcontrol_cpp_interfaces::msg::TrajectoryStatus;

namespace
{

enum class State {NoPlan, Planned, LiningUp, LinedUp, Advancing, Ready, Stepping, Stepped, FinalStep, Finished};

const char * stateName(State state)
{
  switch (state) {
    case State::NoPlan: return "no_plan";
    case State::Planned: return "planned";
    case State::LiningUp: return "lining_up";
    case State::LinedUp: return "lined_up";
    case State::Advancing: return "advancing";
    case State::Ready: return "ready";
    case State::Stepping: return "stepping";
    case State::Stepped: return "stepped";
    case State::FinalStep: return "final_step";
    case State::Finished: return "finished";
  }
  return "unknown";
}

geometry_msgs::msg::Point toPointMsg(const Vector3 & mm)
{
  geometry_msgs::msg::Point point;
  point.x = mm.x() / 1000.0;
  point.y = mm.y() / 1000.0;
  point.z = mm.z() / 1000.0;
  return point;
}

geometry_msgs::msg::Vector3 toVectorMsg(const Vector3 & mm)
{
  geometry_msgs::msg::Vector3 vector;
  vector.x = mm.x() / 1000.0;
  vector.y = mm.y() / 1000.0;
  vector.z = mm.z() / 1000.0;
  return vector;
}

std::string formatMm(const Vector3 & mm)
{
  char text[96];
  std::snprintf(text, sizeof(text), "(%.2f, %.2f, %.2f) mm", mm.x(), mm.y(), mm.z());
  return text;
}

constexpr double kMonitorPeriodS = 0.05;  // how often the move and the controller's activation are checked

}  // namespace

class TrajcontrolController : public controller_interface::ControllerInterface
{
public:
  // ------------------------------------------ Lifecycle ------------------------------------------

  CallbackReturn on_init() override
  {
    try {
      const InsertionOptions defaults;
      auto_declare<std::vector<std::string>>("joints", {"horizontal_joint", "insertion_joint", "vertical_joint"});
      auto_declare<std::string>("base_frame", "base_link");
      auto_declare<std::string>("target_topic", "/planning/target");
      auto_declare<std::string>("skin_entry_topic", "/planning/skin_entry");
      auto_declare<std::string>("tip_topic", "/needle/state/tip");
      auto_declare<std::string>("joint_states_topic", "/joint_states");
      auto_declare<double>("tip_timeout_s", 1.0);
      auto_declare<double>("next_step_preview_period_s", 0.2);
      auto_declare<double>("move_timeout_s", 30.0);
      auto_declare<int>("horizon", defaults.horizon);
      auto_declare<double>("insertion_step", defaults.insertion_step);
      auto_declare<double>("safe_limit", defaults.safe_limit);
      auto_declare<double>("move_tolerance", defaults.move_tolerance);
      auto_declare<double>("alpha", defaults.alpha);
      auto_declare<std::vector<double>>("weights", {1.0, 1.0, 3.5, 3.5});
      auto_declare<double>("smoothness_weight", 0.0);
      auto_declare<std::string>("initial_jacobian", "default");
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_node()->get_logger(), "Declaring the parameters failed: %s", error.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    auto node = get_node();
    try {
      joint_names_ = node->get_parameter("joints").as_string_array();
      if (joint_names_.size() != 3) {
        throw std::invalid_argument("joints needs 3 joints: horizontal (robot x), insertion (y), vertical (z)");
      }
      base_frame_ = node->get_parameter("base_frame").as_string();
      tip_timeout_ = node->get_parameter("tip_timeout_s").as_double();
      preview_period_ = node->get_parameter("next_step_preview_period_s").as_double();
      move_timeout_ = node->get_parameter("move_timeout_s").as_double();

      InsertionOptions options;
      options.horizon = static_cast<int>(node->get_parameter("horizon").as_int());
      options.insertion_step = node->get_parameter("insertion_step").as_double();
      options.safe_limit = node->get_parameter("safe_limit").as_double();
      options.move_tolerance = node->get_parameter("move_tolerance").as_double();
      options.alpha = node->get_parameter("alpha").as_double();
      const auto weights = node->get_parameter("weights").as_double_array();
      if (weights.size() != 4) {
        throw std::invalid_argument("weights needs 4 values: x, z, horizontal angle, vertical angle");
      }
      options.controller.weights = Vector4(weights[0], weights[1], weights[2], weights[3]);
      options.controller.smoothness_weight = node->get_parameter("smoothness_weight").as_double();
      // A name: config/jacobian_<name>.csv of this package (default, straight). Otherwise a CSV file's path.
      const std::string initial_jacobian = node->get_parameter("initial_jacobian").as_string();
      const bool is_path = initial_jacobian.find('/') != std::string::npos ||
        (initial_jacobian.size() > 4 && initial_jacobian.compare(initial_jacobian.size() - 4, 4, ".csv") == 0);
      const std::string jacobian_file = is_path ? initial_jacobian :
        ament_index_cpp::get_package_share_directory("trajcontrol_cpp") + "/config/jacobian_" + initial_jacobian + ".csv";
      controller_ = std::make_unique<InsertionController>(loadJacobianCsv(jacobian_file), options);
      RCLCPP_INFO(node->get_logger(), "Initial Jacobian %s: %s", initial_jacobian.c_str(), jacobian_file.c_str());
    } catch (const std::exception & error) {
      RCLCPP_ERROR(node->get_logger(), "Configuration failed: %s", error.what());
      return CallbackReturn::ERROR;
    }
    readJointLimits();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node, true);

    target_subscription_ = node->create_subscription<geometry_msgs::msg::PointStamped>(
      node->get_parameter("target_topic").as_string(), 10,
      [this](geometry_msgs::msg::PointStamped::ConstSharedPtr point) {onPlanPoint(*point, true);});
    skin_entry_subscription_ = node->create_subscription<geometry_msgs::msg::PointStamped>(
      node->get_parameter("skin_entry_topic").as_string(), 10,
      [this](geometry_msgs::msg::PointStamped::ConstSharedPtr point) {onPlanPoint(*point, false);});
    tip_subscription_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
      node->get_parameter("tip_topic").as_string(), rclcpp::QoS(1),
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr pose) {onTip(*pose);});
    // While inactive, the realtime loop does not read the joints: the robot position comes from the joint states
    joint_state_subscription_ = node->create_subscription<sensor_msgs::msg::JointState>(
      node->get_parameter("joint_states_topic").as_string(), 10,
      [this](sensor_msgs::msg::JointState::ConstSharedPtr message) {onJointStates(*message);});

    // A plain publisher, not the lifecycle node's: the status is also published while the controller is
    // inactive. Transient local: the latest status for subscribers that start later (e.g. Slicer).
    status_publisher_ = rclcpp::create_publisher<TrajectoryStatus>(
      node->get_node_topics_interface(), "~/status", rclcpp::QoS(1).transient_local());

    line_up_service_ = node->create_service<Trigger>("~/line_up",
      [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr response) {onLineUp(*response);});
    advance_service_ = node->create_service<Trigger>("~/advance",
      [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr response) {onAdvance(*response);});
    step_service_ = node->create_service<Trigger>("~/step",
      [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr response) {onStep(*response);});
    reset_service_ = node->create_service<Trigger>("~/reset",
      [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr response) {onReset(*response);});

    monitor_timer_ = node->create_wall_timer(
      std::chrono::duration<double>(kMonitorPeriodS), [this]() {onMonitor();});

    state_ = State::NoPlan;
    setMessage("Waiting for the target and skin entry");
    publishStatus();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    monitor_timer_.reset();
    line_up_service_.reset();
    advance_service_.reset();
    step_service_.reset();
    reset_service_.reset();
    status_publisher_.reset();
    target_subscription_.reset();
    skin_entry_subscription_.reset();
    tip_subscription_.reset();
    joint_state_subscription_.reset();
    tf_listener_.reset();
    tf_buffer_.reset();
    controller_.reset();
    return CallbackReturn::SUCCESS;
  }

  InterfaceConfiguration command_interface_configuration() const override
  {
    InterfaceConfiguration configuration{interface_configuration_type::INDIVIDUAL, {}};
    for (const auto & joint : joint_names_) {
      configuration.names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
    }
    return configuration;
  }

  InterfaceConfiguration state_interface_configuration() const override
  {
    return command_interface_configuration();  // the same names: <joint>/position
  }

  // Runs in the realtime loop (switching controllers happens there): no allocation, no ROS calls
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    for (size_t axis = 0; axis < 3; ++axis) {
      const auto value = state_interfaces_[axis].get_optional();
      if (!value || !std::isfinite(*value)) {
        return CallbackReturn::ERROR;
      }
      hold_[axis] = *value;
    }
    // Targets sent before this activation are not used: hold the robot where it is
    active_generation_.fetch_add(1);
    active_.store(true);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    active_.store(false);
    measured_valid_.store(false);
    return CallbackReturn::SUCCESS;
  }

  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    bool measured = true;
    for (size_t axis = 0; axis < 3; ++axis) {
      const auto value = state_interfaces_[axis].get_optional();
      if (value) {
        measured_[axis].store(*value);
      } else {
        measured = false;  // e.g. the hardware is busy: keep the previous values
      }
    }
    if (measured) {
      measured_valid_.store(true);
    }

    const Target * target = target_buffer_.readFromRT();
    const bool has_target = target != nullptr && target->generation == active_generation_.load();
    for (size_t axis = 0; axis < 3; ++axis) {
      if (!command_interfaces_[axis].set_value(has_target ? target->position[axis] : hold_[axis])) {
        return controller_interface::return_type::ERROR;
      }
    }
    return controller_interface::return_type::OK;
  }

private:
  struct Target
  {
    uint64_t generation = 0;    // the activation it was sent in
    std::array<double, 3> position{};  // joint positions [m]
  };

  void readJointLimits()
  {
    for (auto & limit : limits_) {
      limit = {-std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
    }
    urdf::Model model;
    if (get_robot_description().empty() || !model.initString(get_robot_description())) {
      RCLCPP_WARN(get_node()->get_logger(), "No robot description: commands are not limited to the joint limits");
      return;
    }
    for (size_t axis = 0; axis < 3; ++axis) {
      const auto joint = model.getJoint(joint_names_[axis]);
      if (joint && joint->limits) {
        limits_[axis] = {joint->limits->lower, joint->limits->upper};
      } else {
        RCLCPP_WARN(get_node()->get_logger(), "No limits for %s in the robot description", joint_names_[axis].c_str());
      }
    }
  }

  // ------------------------------------------- Inputs -------------------------------------------

  // Before lining up, the points make the plan. Once lined up, a new point plans again from the start
  // (line up again). Once at the skin entry the needle path is set, but the target may still move
  // (deeper than the insertion so far) between steps: the next steps then aim for it.
  void onPlanPoint(const geometry_msgs::msg::PointStamped & point, bool is_target)
  {
    const char * name = is_target ? "target" : "skin entry";
    const bool inserting = state_ == State::Ready || state_ == State::Stepped || state_ == State::FinalStep;
    std::string refusal;
    if (state_ == State::LiningUp || state_ == State::Advancing || state_ == State::Stepping) {
      refusal = "the robot is moving. Send it again once the move is done.";
    } else if (state_ == State::Finished) {
      refusal = "the insertion is finished. Reset to plan again.";
    } else if (inserting && !is_target) {
      refusal = "the needle is already at the skin entry. Reset to plan again.";
    }
    if (!refusal.empty()) {
      setMessage(std::string("Ignored a new ") + name + ": " + refusal, true);
      publishStatus();
      return;
    }

    Vector3 position;
    try {
      const Eigen::Isometry3d to_base = tf2::transformToEigen(
        tf_buffer_->lookupTransform(base_frame_, point.header.frame_id, tf2::TimePointZero));
      position = 1000.0 * (to_base * Eigen::Vector3d(point.point.x, point.point.y, point.point.z));  // m to mm
    } catch (const tf2::TransformException & error) {
      setMessage(std::string("Cannot use the ") + name + ": no transform from " + point.header.frame_id +
        " to " + base_frame_ + " (" + error.what() + "). Is the registration published?", true);
      publishStatus();
      return;
    }
    RCLCPP_INFO(get_node()->get_logger(), "%s = (%.2f, %.2f, %.2f) mm in %s", name, position.x(), position.y(),
      position.z(), base_frame_.c_str());

    if (inserting) {
      updateTarget(position);
      publishStatus();
      return;
    }

    (is_target ? target_input_ : skin_entry_input_) = position;
    if (target_input_ && skin_entry_input_) {
      const bool replan = state_ == State::LinedUp;
      controller_->setPlan(*target_input_, *skin_entry_input_);
      state_ = State::Planned;
      const Vector3 & entry = controller_->skinEntry();
      setMessage("Planned " + std::to_string(controller_->totalSteps()) + " steps. " +
        (replan ? "The plan changed: line up with the target again." : "Line up with the target next."));
      RCLCPP_INFO(get_node()->get_logger(), "Skin entry = (%.2f, %.2f, %.2f) mm, %d steps of %.1f mm",
        entry.x(), entry.y(), entry.z(), controller_->totalSteps(), controller_->options().insertion_step);
    } else {
      setMessage(std::string("Received the ") + name + ", waiting for the " + (is_target ? "skin entry" : "target"));
    }
    publishStatus();
  }

  // A new target during the insertion [mm in the base frame]
  void updateTarget(const Vector3 & target)
  {
    const Vector3 previous = controller_->target();
    try {
      controller_->setTarget(target);
    } catch (const std::invalid_argument & error) {
      setMessage(std::string("Ignored the new target: ") + error.what(), true);
      return;
    }
    target_input_ = target;
    // The last step may now be short of the target depth, or already at it
    if (last_step_ && state_ != State::Ready) {
      state_ = controller_->isFinalStep(last_step_->tip) ? State::FinalStep : State::Stepped;
    }
    const Vector3 change = target - previous;
    RCLCPP_INFO(get_node()->get_logger(), "Target moved by (%.2f, %.2f, %.2f) mm: %d steps in all, %d done",
      change.x(), change.y(), change.z(), controller_->totalSteps(), controller_->step());
    setMessage("Target moved by " + formatMm(change) + ": " +
      (state_ == State::FinalStep ? std::string("the target depth is reached. Step again to record the final tip.") :
      std::to_string(controller_->totalSteps() - controller_->step()) + " steps to go."));
  }

  void onTip(const geometry_msgs::msg::PoseStamped & pose)
  {
    const auto & p = pose.pose.position;
    const auto & q = pose.pose.orientation;
    tip_ = tipState(1000.0 * Vector3(p.x, p.y, p.z), Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized());
    tip_received_ = get_node()->now();

    // Preview of the next step: published when it changes, at most once per preview period
    if ((tip_received_ - last_preview_).seconds() >= preview_period_) {
      last_preview_ = tip_received_;
      if (!sameStep(computeNextStep(), published_next_step_)) {
        publishStatus();
      }
    }
  }

  // The robot position [mm]: from the realtime loop while the controller is active, otherwise from the
  // joint states (e.g. while position_controller moves the robot)
  void readRobot()
  {
    if (measured_valid_.load()) {
      robot_ = Vector3(1000.0 * measured_[0].load(), 1000.0 * measured_[1].load(), 1000.0 * measured_[2].load());
    } else if (joint_states_robot_) {
      robot_ = joint_states_robot_;
    }
  }

  void onJointStates(const sensor_msgs::msg::JointState & message)
  {
    Vector3 position;
    for (int axis = 0; axis < 3; ++axis) {
      const auto it = std::find(message.name.begin(), message.name.end(), joint_names_[axis]);
      const auto index = static_cast<size_t>(it - message.name.begin());
      if (it == message.name.end() || index >= message.position.size()) {
        return;
      }
      position(axis) = 1000.0 * message.position[index];
    }
    joint_states_robot_ = position;
  }

  // The next step as Step would compute it now, on a copy of the controller, or nothing when Step is not possible
  std::optional<StepCommand> computeNextStep() const
  {
    if ((state_ != State::Ready && state_ != State::Stepped) || move_ || !tip_ || !robot_ || !active_.load()) {
      return std::nullopt;
    }
    InsertionController preview(*controller_);
    return preview.nextStep(*robot_, *tip_);
  }

  static bool sameStep(const std::optional<StepCommand> & a, const std::optional<StepCommand> & b)
  {
    if (!a || !b) {
      return !a && !b;
    }
    return a->step == b->step && (a->command - b->command).cwiseAbs().maxCoeff() < 0.01 &&  // [mm]
           a->saturated_horizontal == b->saturated_horizontal && a->saturated_vertical == b->saturated_vertical;
  }

  // ------------------------------------------ Commands ------------------------------------------

  void onLineUp(Trigger::Response & response)
  {
    if (!checkReady(response, {State::Planned, State::LinedUp}, "Line up", "a plan (target and skin entry)")) {
      return;
    }
    const Vector3 command = controller_->lineUpCommand(*robot_);
    respond(response, true, "Lining up with the target");
    move(command, State::LiningUp, [this]() {
        initial_point_ = robot_;
        state_ = State::LinedUp;
        setMessage("Lined up with the target. Advance to the skin entry next.");
      });
  }

  void onAdvance(Trigger::Response & response)
  {
    if (!checkReady(response, {State::LinedUp}, "Advance", "lining up with the target first")) {
      return;
    }
    respond(response, true, "Advancing to the skin entry");
    move(controller_->advanceCommand(), State::Advancing, [this]() {
        state_ = State::Ready;
        setMessage("At the skin entry. Ready for insertion steps.");
      });
  }

  void onStep(Trigger::Response & response)
  {
    if (!checkReady(response, {State::Ready, State::Stepped, State::FinalStep}, "Step", "being at the skin entry")) {
      return;
    }
    if (!tip_ || (get_node()->now() - tip_received_).seconds() > tip_timeout_) {
      respond(response, false, "Step needs the needle tip: no tip received in the last " +
        std::to_string(tip_timeout_) + " s. Is needle_tip_node running with the shape-sensing needle?");
      return;
    }

    if (state_ == State::FinalStep) {
      // As the original: after the last step, record the final tip
      final_tip_ = tip_;
      state_ = State::Finished;
      const Vector5 error = *tip_ - controller_->goal();
      RCLCPP_INFO(get_node()->get_logger(),
        "\n****** FINAL ******\nTarget: (%f, %f, %f)\nTip: (%f, %f, %f)\nError: (%f, %f, %f / %f, %f rad)"
        "\nRobot: (%f, %f, %f)\n*********************",
        controller_->target().x(), controller_->target().y(), controller_->target().z(),
        (*tip_)(0), (*tip_)(1), (*tip_)(2), error(0), error(1), error(2), error(3), error(4),
        robot_->x(), robot_->y(), robot_->z());
      setMessage("Insertion finished. Final tip error: " + formatMm(error.head<3>()));
      respond(response, true, message_);
      publishStatus();
      return;
    }

    // A step that fails is undone, so that it can be tried again
    previous_controller_ = std::make_unique<InsertionController>(*controller_);
    const StepCommand step = controller_->nextStep(*robot_, *tip_);
    last_step_ = step;
    logStep(step);
    respond(response, true, "Step " + std::to_string(step.step));
    move(step.command, State::Stepping, [this, step]() {
        RCLCPP_INFO(get_node()->get_logger(), "Step %d reached", step.step);
        if (controller_->isFinalStep(step.tip)) {
          state_ = State::FinalStep;
          setMessage("Step " + std::to_string(step.step) + " done: target depth reached. "
            "Step again to record the final tip once the needle shape is updated.");
        } else {
          state_ = State::Stepped;
          setMessage("Step " + std::to_string(step.step) + " done");
        }
      }, [this]() {
        controller_ = std::move(previous_controller_);
        last_step_.reset();
      });
  }

  void onReset(Trigger::Response & response)
  {
    if (move_) {
      respond(response, false, "Reset is not possible during a move: wait for it to finish.");
      return;
    }
    controller_->reset();
    target_input_.reset();
    skin_entry_input_.reset();
    initial_point_.reset();
    last_step_.reset();
    final_tip_.reset();
    command_.reset();
    state_ = State::NoPlan;
    setMessage("Reset. Waiting for the target and skin entry.");
    respond(response, true, message_);
    publishStatus();
  }

  // Checks what every move needs: no move in progress, an allowed state, the controller active, the robot position
  bool checkReady(Trigger::Response & response, std::initializer_list<State> allowed, const std::string & command,
    const std::string & needs)
  {
    if (move_) {
      respond(response, false, command + " is not possible during a move.");
      return false;
    }
    bool is_allowed = false;
    for (State state : allowed) {
      is_allowed = is_allowed || state_ == state;
    }
    if (!is_allowed) {
      respond(response, false, command + " needs " + needs + " (state: " + stateName(state_) + ").");
      return false;
    }
    if (!active_.load()) {
      respond(response, false, command + " needs the trajcontrol controller active, in place of the robot's "
        "position controller: ros2 control switch_controllers --deactivate position_controller --activate trajcontrol");
      return false;
    }
    readRobot();
    if (!robot_) {
      respond(response, false, command + " needs the robot position: the controller has not read the joints yet.");
      return false;
    }
    return true;
  }

  void respond(Trigger::Response & response, bool success, const std::string & message)
  {
    response.success = success;
    response.message = message;
    if (!success) {
      RCLCPP_WARN(get_node()->get_logger(), "%s", message.c_str());
      setMessage(message, true);
      publishStatus();
    }
  }

  // ------------------------------------------ Robot moves ------------------------------------------

  struct Move
  {
    Vector3 goal;              // robot frame [mm], within the joint limits
    State state_before;        // the state to return to if the move fails
    rclcpp::Time started;
    std::function<void()> on_success, on_failure;
  };

  // Starts a move to position [mm]: the realtime loop commands it from its next cycle. While it runs, the state
  // is moving_state; once the joints are within move_tolerance of it, on_success runs. A move that fails
  // (timeout, or the controller deactivated) returns to the state before it and runs on_failure.
  void move(const Vector3 & position, State moving_state, std::function<void()> on_success,
    std::function<void()> on_failure = nullptr)
  {
    Target target;
    target.generation = active_generation_.load();
    Vector3 goal = position;
    for (size_t axis = 0; axis < 3; ++axis) {
      const double joint = std::clamp(position(axis) / 1000.0, limits_[axis].first, limits_[axis].second);
      if (joint != position(axis) / 1000.0) {
        RCLCPP_WARN(get_node()->get_logger(), "%s limited to its range: %.2f mm instead of %.2f mm",
          joint_names_[axis].c_str(), 1000.0 * joint, position(axis));
      }
      target.position[axis] = joint;
      goal(axis) = 1000.0 * joint;
    }

    move_ = Move{goal, state_, get_node()->now(), std::move(on_success), std::move(on_failure)};
    state_ = moving_state;
    command_ = goal;
    target_buffer_.writeFromNonRT(target);
    RCLCPP_INFO(get_node()->get_logger(), "Move: %.4f, %.4f, %.4f mm", goal.x(), goal.y(), goal.z());
    setMessage(std::string(stateName(moving_state)) + ": moving to " + formatMm(goal));
    publishStatus();
  }

  void failMove(const std::string & reason)
  {
    Move failed = std::move(*move_);
    move_.reset();
    state_ = failed.state_before;
    if (failed.on_failure) {
      failed.on_failure();
    }
    setMessage("Move failed: " + reason, true);
    RCLCPP_ERROR(get_node()->get_logger(), "Move failed: %s", reason.c_str());
    publishStatus();
  }

  // Every kMonitorPeriodS: follows the controller's activation and the move in progress
  void onMonitor()
  {
    const bool active = active_.load();
    readRobot();
    if (move_ && !active) {
      failMove("the trajcontrol controller was deactivated during the move");
    } else if (move_) {
      const double distance = (*robot_ - move_->goal).cwiseAbs().maxCoeff();
      if (measured_valid_.load() && distance <= controller_->options().move_tolerance) {
        Move done = std::move(*move_);
        move_.reset();
        done.on_success();
        publishStatus();
      } else if ((get_node()->now() - move_->started).seconds() > move_timeout_) {
        failMove("timeout: still " + std::to_string(distance) + " mm from the goal after " +
          std::to_string(move_timeout_) + " s");
      }
    }
    if (active != published_active_) {
      publishStatus();  // e.g. Slicer shows whether the controller is active
    } else if ((moved(robot_, published_robot_) || moved(statusTip(), published_tip_)) &&
      (get_node()->now() - last_status_).seconds() >= preview_period_)
    {
      publishStatus();  // the robot or the tip moved, e.g. through position_controller while inactive
    }
  }

  // ------------------------------------------- Status -------------------------------------------

  // Whether a position changed by more than 0.01 mm since the last status
  template<typename Vector>
  static bool moved(const std::optional<Vector> & now, const std::optional<Vector> & published)
  {
    if (!now || !published) {
      return now.has_value() != published.has_value();
    }
    return (now->template head<3>() - published->template head<3>()).cwiseAbs().maxCoeff() > 0.01;
  }

  // The tip in the status: the final tip, else the tip of the last step, else the latest tip
  std::optional<Vector5> statusTip() const
  {
    return final_tip_ ? final_tip_ : (last_step_ ? std::optional<Vector5>(last_step_->tip) : tip_);
  }

  void setMessage(const std::string & message, bool is_error = false)
  {
    message_ = message;
    message_is_error_ = is_error;
  }

  void logStep(const StepCommand & step)
  {
    const Vector5 & e = step.tip_error;
    RCLCPP_INFO(get_node()->get_logger(),
      "\n****** STEP #%d ******\nInsertion depth: %f\nTarget: (%f, %f, %f)\nTip: (%f, %f, %f)"
      "\nError: (%f, %f, %f / %f, %f rad)\nRobot: (%f, %f, %f)\nCmd: (%f, %f, %f)%s%s\n*********************",
      step.step, step.robot.y() - controller_->skinEntry().y(),
      controller_->target().x(), controller_->target().y(), controller_->target().z(),
      step.tip(0), step.tip(1), step.tip(2), e(0), e(1), e(2), e(3), e(4),
      step.robot.x(), step.robot.y(), step.robot.z(), step.command.x(), step.command.y(), step.command.z(),
      step.corrected ? "" : " (no correction)",
      step.saturated_horizontal || step.saturated_vertical ? " (correction saturated)" : "");
  }

  void publishStatus()
  {
    TrajectoryStatus status;
    status.header.stamp = get_node()->now();
    status.header.frame_id = base_frame_;
    status.state = stateName(state_);
    status.message = message_;
    status.message_is_error = message_is_error_;
    status.robot_busy = move_.has_value();
    published_active_ = active_.load();
    published_robot_ = robot_;
    last_status_ = get_node()->now();
    status.controller_active = published_active_;

    if (controller_->hasPlan()) {
      status.target = toPointMsg(controller_->target());
      status.skin_entry = toPointMsg(controller_->skinEntry());
      status.total_steps = controller_->totalSteps();
    }
    if (initial_point_) {
      status.initial_point = toPointMsg(*initial_point_);
    }
    status.step = controller_->step();
    status.insertion_step = controller_->options().insertion_step / 1000.0;
    if (robot_) {
      status.robot_position = toPointMsg(*robot_);
      if (controller_->hasPlan()) {
        status.depth = (robot_->y() - controller_->skinEntry().y()) / 1000.0;
      }
    }
    const std::optional<Vector5> tip = statusTip();
    published_tip_ = tip;
    if (tip) {
      status.tip = toPointMsg(tip->head<3>());
      status.tip_angle_horizontal = (*tip)(3);
      status.tip_angle_vertical = (*tip)(4);
      if (controller_->hasPlan()) {
        const Vector5 error = *tip - controller_->goal();
        status.tip_error = toVectorMsg(error.head<3>());
        status.tip_angle_error_horizontal = error(3);
        status.tip_angle_error_vertical = error(4);
      }
    }
    if (command_) {
      status.command = toPointMsg(*command_);
    }
    if (last_step_) {
      const StepCommand & step = *last_step_;
      status.correction = toVectorMsg(Vector3(step.command.x() - step.robot.x(), 0.0, step.command.z() - step.robot.z()));
      status.saturated_horizontal = step.saturated_horizontal;
      status.saturated_vertical = step.saturated_vertical;
      if (step.prediction) {
        const StepPrediction & prediction = *step.prediction;
        const auto & options = controller_->options();
        for (size_t k = 0; k < prediction.robot.size(); ++k) {
          const double depth = std::min(controller_->target().y(),
            controller_->skinEntry().y() + options.insertion_step * (step.step + static_cast<int>(k)));
          status.predicted_robot_positions.push_back(
            toPointMsg(Vector3(prediction.robot[k].x(), depth, prediction.robot[k].y())));
          status.predicted_tips.push_back(toPointMsg(prediction.tip[k].head<3>()));
        }
        status.expected_final_tip_error = toVectorMsg(prediction.tip.back().head<3>() - controller_->target());
      }
      for (int row = 0; row < 5; ++row) {
        for (int column = 0; column < 3; ++column) {
          status.jacobian[3 * row + column] = step.jacobian(row, column);
        }
      }
    }
    published_next_step_ = computeNextStep();
    if (published_next_step_) {
      const StepCommand & next = *published_next_step_;
      status.next_valid = true;
      status.next_step = next.step;
      status.next_command = toPointMsg(next.command);
      status.next_correction = toVectorMsg(Vector3(next.command.x() - next.robot.x(), 0.0, next.command.z() - next.robot.z()));
      status.next_saturated_horizontal = next.saturated_horizontal;
      status.next_saturated_vertical = next.saturated_vertical;
    }
    status_publisher_->publish(status);
  }

  // Parameters
  std::vector<std::string> joint_names_;
  std::string base_frame_;
  double tip_timeout_ = 1.0;
  double preview_period_ = 0.2;
  double move_timeout_ = 30.0;
  std::array<std::pair<double, double>, 3> limits_{};  // joint limits [m]

  // Shared with the realtime loop
  realtime_tools::RealtimeBuffer<Target> target_buffer_;  // written outside, read in the loop
  std::array<std::atomic<double>, 3> measured_{};          // joint positions [m], written in the loop
  std::atomic<bool> measured_valid_{false};
  std::atomic<bool> active_{false};
  std::atomic<uint64_t> active_generation_{0};
  std::array<double, 3> hold_{};                           // realtime loop only

  // Insertion
  std::unique_ptr<InsertionController> controller_;
  std::unique_ptr<InsertionController> previous_controller_;
  State state_ = State::NoPlan;
  std::optional<Vector3> target_input_, skin_entry_input_, initial_point_, command_;
  std::optional<StepCommand> last_step_;
  std::optional<Vector5> final_tip_;
  std::optional<Move> move_;
  std::string message_;
  bool message_is_error_ = false;
  bool published_active_ = false;
  std::optional<Vector3> published_robot_;  // robot position in the last status [mm]
  std::optional<Vector5> published_tip_;  // tip in the last status [mm, rad]
  rclcpp::Time last_status_{0, 0, RCL_ROS_TIME};
  std::optional<Vector3> joint_states_robot_;  // [mm]

  // Measurements
  std::optional<Vector3> robot_;  // [mm]
  std::optional<Vector5> tip_;    // [mm, rad]
  rclcpp::Time tip_received_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_preview_{0, 0, RCL_ROS_TIME};
  std::optional<StepCommand> published_next_step_;

  // ROS
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr target_subscription_, skin_entry_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr tip_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
  rclcpp::Publisher<TrajectoryStatus>::SharedPtr status_publisher_;
  rclcpp::Service<Trigger>::SharedPtr line_up_service_, advance_service_, step_service_, reset_service_;
  rclcpp::TimerBase::SharedPtr monitor_timer_;
};

}  // namespace trajcontrol_cpp

PLUGINLIB_EXPORT_CLASS(trajcontrol_cpp::TrajcontrolController, controller_interface::ControllerInterface)
