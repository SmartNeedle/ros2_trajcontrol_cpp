# State of a needle insertion controlled by trajcontrol_node, published on /trajcontrol/status after
# every change. Positions are in the robot's base_link frame (header.frame_id) in meters, angles in
# radians, as everywhere in ROS. (The robot's own move action uses millimeters.)

std_msgs/Header header

# Where the insertion is:
#   no_plan        waiting for the target and skin entry
#   planned        target and skin entry received: line up with the target next
#   lining_up      moving to the target's horizontal and vertical position, at the current insertion
#   lined_up       lined up: advance to the skin entry next
#   advancing      inserting until the needle tip is at the skin entry
#   ready          at the skin entry: insertion steps can start
#   stepping       an insertion step is moving
#   stepped        a step finished: ready for the next one
#   final_step     the target depth is reached: the next Step records the final tip
#   finished       insertion finished
# A move that fails returns to the state before it, with the reason in message, so the command can
# be tried again.
string state
string message          # what happened last, for the user
bool message_is_error   # message reports a failure or a refused command

bool robot_busy         # a move is in progress
bool controller_active  # the trajcontrol controller holds the robot's joints (ros2_control): moves need it

# Plan
geometry_msgs/Point target
geometry_msgs/Point skin_entry       # x and z of the target, depth (y) of the skin entry
geometry_msgs/Point initial_point    # robot position after lining up

# Insertion
int32 step              # insertion steps done (the first is a straight push)
int32 total_steps       # steps planned from skin entry to target
float64 insertion_step  # step length [m]
float64 depth           # insertion from the skin entry [m]

# Current measurements, before the latest step
geometry_msgs/Point robot_position   # needle guide position (horizontal x, insertion y, vertical z)
# Needle tip, from the shape-sensing needle: the tip the last step was computed from (so it
# matches the error, command and Jacobian below); the final tip once finished; before the
# first step, the latest tip. The live shape is /needle/state/current_shape.
geometry_msgs/Point tip
float64 tip_angle_horizontal
float64 tip_angle_vertical

# Tip error to the target: tip - target, and tip angles (the goal angles are 0)
geometry_msgs/Vector3 tip_error
float64 tip_angle_error_horizontal
float64 tip_angle_error_vertical

# Latest command
geometry_msgs/Point command          # robot position sent for this step
geometry_msgs/Vector3 correction     # lateral correction of this step: command - robot position (x, z; y is the insertion)
bool saturated_horizontal            # the correction reached the safety limit around the skin entry
bool saturated_vertical

# Next step, as Step would compute it now from the latest tip and robot position. Recomputed as
# the needle tip updates (at most next_step_preview_period_s apart) while Step is possible
# (states ready and stepped) and the robot is not moving; next_valid is false otherwise. The first
# step is a straight push, so its correction is 0.
bool next_valid
int32 next_step                      # number of the next step
geometry_msgs/Point next_command     # robot position the next step would send
geometry_msgs/Vector3 next_correction  # next_command - robot position (x, z; y is the insertion)
bool next_saturated_horizontal
bool next_saturated_vertical

# Controller prediction over the horizon for this step (empty for straight steps)
geometry_msgs/Point[] predicted_robot_positions
geometry_msgs/Point[] predicted_tips
geometry_msgs/Vector3 expected_final_tip_error

# Needle Jacobian used for this step: 5 x 3, row-major. Rows: tip x, y, z, horizontal angle,
# vertical angle. Columns: robot x, y, z. Units of mm and rad, as in the original trajcontrol.
float64[15] jacobian
