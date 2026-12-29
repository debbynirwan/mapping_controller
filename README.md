# mapping_controller
Webots ROS2 Mapping Controller

## Description
The Mapping Controller package starts e-puck robot on Webots Simulator to bounce for mapping the environment.
The maps can be the simple mapping from webots_ros2 or probability mapping.
The maps will be saved at the given path.

## Supported Versions
| ROS 2 | Webots | webots_ros2 |
|---|---|---|
| Humble, Jazzy | R2025a | 2025.0.0, installed by `rosdep` |
| Lyrical | R2025a | no binary package, build [webots_ros2](https://github.com/cyberbotics/webots_ros2) from source |

Install [Webots](https://cyberbotics.com) first. The first launch takes longer, because Webots downloads the models of the world.

## Build
The following instructions assume that a ROS2 workspace is already set up.
```commandline
rosdep update
rosdep install -i --from-path src --rosdistro $ROS_DISTRO -y
colcon build --packages-select mapping_controller
. install/setup.bash
```

## Execution
After building and installing the package, you can launch the simulation.

### Simple Mapping with rviz2
```commandline
ros2 launch mapping_controller mapping_controller_launch.py mapper:=true rviz:=true mapping_time:=3
```
mapping_time is the time for the robot to bounce in minute, for example `3` or `0.5`.

### Probability Mapping with rviz2
```commandline
ros2 launch mapping_controller mapping_controller_launch.py probability:=true rviz:=true mapping_time:=3
```

### Specifying path
By default the map is saved at home directory, to change it use path parameter. The directory must exist.
```commandline
ros2 launch mapping_controller mapping_controller_launch.py probability:=true rviz:=true mapping_time:=3 path:="/home/$USER/Documents"
```

To see all launch arguments:
```commandline
ros2 launch mapping_controller mapping_controller_launch.py --show-args
```

### Known Issue
On Jazzy, the robot sometimes doesn't move and the log shows `Failed to activate controller : diffdrive_controller`. This is a race condition in the launch file of `webots_ros2_epuck` 2025.0.0, which also happens without this package. Stop the launch and start it again.

### Velocity Command
`random_bounce` publishes `TwistStamped` on `/cmd_vel`, or `Twist` on Humble. Set its ROS parameter `stamped_cmd_vel` to override it.

### Map File Example
the map file looks like:

![alt text](resource/prob_map.png)

## Test
```commandline
colcon test --packages-select mapping_controller
colcon test-result --verbose
```

## Dependencies
[webots_ros2](https://github.com/cyberbotics/webots_ros2) (`webots_ros2_epuck`)

## Documentation
If you're interested in understanding the details, please read my post [here](https://towardsdatascience.com/occupancy-grid-mapping-with-webots-and-ros2-a6162a644fab)

## Issues
Please report issues if you found bugs or raise a Pull Request.
