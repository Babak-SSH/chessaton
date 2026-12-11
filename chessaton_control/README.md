# chessaton_control

chessaton's classes and interfaces to control movements of arm.

```bash
.
├── CMakeLists.txt
├── include
│   ├── find_object_position.hpp            # Service and node to find positions of the objects using opencv 
│   └── action_handler.hpp                  # action_handler class to control actions of robot 
├── launch
│   ├── mtc_demo.launch.py                  # launch script to run moveit_task_constructor demo
│   └── pick_place_demo.launch.py           # launch script to run a pick&place demos with camera, depth camera and opencv
├── package.xml
├── README.md
├── rviz
│   ├── movep_demo.rviz                     # setup to show planned trajectories
│   ├── opencv_demo.rviz                    # rviz setup for OpenCV demo 
│   └── mtc_demo.rviz                       # setup for moveit_task_constructor setup
├── scripts
├── src
│   ├── action_handler.cpp                  # action_handler class to control actions of robot
│   ├── find_object_position_node.cpp       # Runs find_object_position node
│   ├── find_object_position.cpp            # Ros2 service to find positions of the objects using opencv
│   ├── movep_demo.cpp                      # demo program to give custom position or pose to robot through CLI
│   ├── mtc_pick_place_demo.cpp             # moveit_task_constructor demo
│   ├── pick_place_demo.cpp                 # pick&place of a box with given coordinates
│   ├── pick_place_depth_demo.cpp           # pick&place of a box with collision avoidance using depth map(octo map)
│   └── pick_place_opencv_demo.cpp          # pick&place of a box using opencv as a ros serviceto find the coordinates
└── world
    ├── pick_place_gui.config               # Gazebo gui config
    ├── simple_pick_place                   # two boxes to perform pick&place demos
    └── simple_pick_place_obstacle          # three boxes, one is obstacle
```
- action handler is the base class to control the robots arm and hand and is used for creating the chess_manager, aside from action control functions there are functions to visualize planned trajectories in rviz, attach objects and handle collisions between them. 

### `movep_demo`:
move TCP to given position/pose.

**Usage:**
- first launch simulation in a terminal :
```
ros2 launch chessaton_moveit_config chessaton.launch.py rviz_config:='./src/chessaton/chessaton_control/rviz/movep_demo.rviz'
```
- then run the movep_demo and choose position or pose as coordinate :
```
ros2 run chessaton_control movep_demo
```

<details>
<summary>Parameters</summary>

- rviz_config: rviz/setup/dir
- use_camera: false (default)

for full list of parameters refer to launch files.
</details>

### `mtc_demo`
moveit task constructor.

**Usage:**
```
ros2 launch chessaton_control mtc_demo.launch.py
```

## Pick and Place demos

### `pick_place_demo`
pick and place with predefined poses.

**Usage:**
```
ros2 launch chessaton_control pick_place_demo.launch.py demo_program:="pick_place_demo"
```

<div>
    <div align="true">
        <img src="../assets/pick_place_demo.gif">
    </div>
</div>

### `pick_place_depth_demo`
pick and place using depth map to avoid collision.
```
ros2 launch chessaton_control pick_place_demo.launch.py demo_program:="pick_place_depth_demo" use_camera:=true enable_octomap:=true world:=$obstacle_world
```
<div>
    <div align="true">
        <img src="../assets/pick_place_depth.gif">
    </div>
</div>

### `pick_place_opencv_demo`
pick and place using OpenCV.
- in this part classic algorithms are used to find the boxes position and convert them to useful pose by fusing them with point cloud data from camera for robot to use, these coords are then sent with Ros2 service call to any program that requests it. 

**Usage**
```
ros2 launch chessaton_control pick_place_demo.launch.py demo_program:="pick_place_opencv_demo"  use_camera:=true enable_service:=true rviz_config:="opencv_demo.rviz"
```

<div>
    <div align="true">
        <img src="../assets/opencv_views.png">
    </div>
</div>

<details>
<summary>Parameters</summary>

- demo_program: demo program to run
- rviz_config: rviz/setup/dir
- use_camera: false (default)
- world: path/to/gz/world
- enable_octomap: false (default)
- enable_service: false (default) TODO: change it to selectable service node rather than boolean option (currently only used in opencv demo)

for full list of parameters refer to launch files.
</details>