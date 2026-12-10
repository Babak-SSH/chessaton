# chessaton_moveit_config

Chessaton's Moveit2 stack related configurations.

```bash
.
├── CMakeLists.txt
├── config                                  # [dir] config files for moveit2
│   ├── chessaton_controllers.yaml          # configuration of Ros2 controllers for different command interfaces
│   ├── joint_limits.yaml                   # velocity and acceleration limits
│   ├── kinematics_4dof.yaml                # ikfast produced kinematics (there are some limits with this kinematic for now)
│   ├── kinematics.yaml                     # default kinematics solver configuration
│   ├── ompl_planning.yaml                  # ompl planner configurations
│   ├── sensor_3d.yaml                      # octomap settings
│   └── servo.yaml                          # configuration for moveit_servo
├── launch                                  
│   └── chessaton.launch.py                 # launch script for motion planning, rviz, gazebo and movegroup
├── package.xml                             
├── README.md
├── rviz                                    
│   └── moveit.rviz                         #rviz2 stup for moveit2 stack
├── scripts                                 
│   └── xacro2srdf.bash                     # convert xacro to srdf
└── srdf                                    
    ├── chessaton_macro.srdf.xacro          # macro for srdf 
    ├── chessaton.srdf                      # semantic information about the robot structure
    └── chessaton.srdf.xacro                # main srdf file
```

- kinematics_4dof.yaml is the kinematic solver produced by ikfast which have some problems when used with moveit2, because moveit2 is made for arms with 6 and higher dof. to overcome this issue, two virtual (fake) joints have been added to hand section (yaw and roll) to be able to use 6dof kinematic solvers.

## Launch files

### `chessaton_moveit_config`
Launches Gazebo simulation with Moveit2 Stack in rviz to control the arm.

**Usage:**
```bash
ros2 launch chessaton_moveit_config chessaton.launch.py
```

<details>
<summary>Parameters</summary>

- use_camera: false (default)

for full list of parameters refer to launch files.
</details>

<div>
    <div align="center">
        <img src="../assets/chessaton_moveit.gif">
    </div>
</div>