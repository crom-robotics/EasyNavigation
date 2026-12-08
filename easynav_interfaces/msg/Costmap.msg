# A costmap with the exact cost of each cell (0 free, 1-252 the closer to an obstacle the
# costlier, 253 inscribed, 254 lethal, 255 unknown). The same map for people is an
# OccupancyGrid, which keeps only 100 levels.

std_msgs/Header header  # stamp: the instant of what it shows

float64 resolution          # m per cell
uint32 width                # cells along x
uint32 height               # cells along y
geometry_msgs/Pose origin   # of cell (0, 0), in the frame of the header

uint8[] data                # row-major from cell (0, 0): width * height cells
