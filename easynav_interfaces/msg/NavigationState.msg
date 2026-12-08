# What the goal manager tells the rest of the navigation: whether there is a mission, whether
# it is paused, and how close a goal must be reached. Published when any of it changes.

std_msgs/Header header

uint8 IDLE=0
uint8 ACTIVE=1

uint8 state
bool paused

# How close to a goal counts as reaching it.
float64 position_tolerance  # m, in the plane
float64 height_tolerance    # m
float64 angle_tolerance     # rad
