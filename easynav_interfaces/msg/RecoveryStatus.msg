# What the recovery system is doing: who commands the robot, which mitigation is at work and
# for which diagnostic. Published when any of it changes.

std_msgs/Header header

# Who commands the robot: "controller", or "recovery:<mitigation>" while a mitigation that
# requires control is at work.
string control_owner

# The mitigation at work ("" for none) and the name of the diagnostic it handles.
string active_mitigation
string active_diagnostic

# Counts the mitigations started: two runs of the same one are told apart.
uint64 episode

# Whether the progress of the mission is held (no goal is taken as reached).
bool mission_held

# The parameters the recovery system changed ("<node>/<parameter>"), until they are restored.
string[] reconfigured_parameters
