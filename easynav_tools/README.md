
# easynav_tools

ROS 2 tools for EasyNav:
- **TUI**: `ros2 run easynav_tools tui`, a CROM component: it reads the shared memory of the
  EasyNav of its machine and namespace (`--ros-args -r __ns:=/robot1`)
- **CLI ros2cli**: `ros2 easynav goal_info|nav_state|twist|navigation_control|timestat`

## Run
```bash
ros2 run easynav_tools tui
ros2 easynav echo --duration 5 --rate 20
ros2 easynav metrics --duration 10
```
