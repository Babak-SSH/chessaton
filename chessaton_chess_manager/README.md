# chessaton_chess_manager

class and programs to play chess using the chessaton arm.

```bash
.
├── CMakeLists.txt
├── include
│   ├── chess_handler.hpp                   # chess_handler header
│   └── position.hpp                        # declaration of position related variables
├── launch
│   ├── chess_demo.launch.py                # launch script to run chess_demo
│   └── chess_robot.launch.py               # launch script to run chess_robot (to play chess on both sides)
├── models                                  # [dir] models of chessboard, chess pieces and tables
│   ├── bishop_black
│   │   ├── meshes
│   │   │   └── bishop.dae
│   │   ├── model.config
│   │   └── model.sdf
|   .
|   .
|   .
│   └── table_top
│       ├── model.config
│       └── model.sdf
├── package.xml
├── README.md
├── src
│   ├── chess_demo.cpp                      # simple program to move a king piece in rows in chessboard
│   ├── chess_engine.cpp                    # Ros2 service to get the bestmove from chess engine
│   ├── chess_handler.cpp                   # chess_handler class handles chess moves 
│   ├── chess_robot.cpp                     # chessaton plays a chess game as both sides
│   ├── engines                             # [dir] chess engines
│   │   └── kojiro                          # my chess engine
│   └── position.cpp                        # definition and values of position related variables
└── worlds                                  # [dir] world files for gazebo
    ├── chess_gz_gui.config                 # gui config for gazebo
    ├── chessboard                          # a chessboard with pieces in standard start position
    └── chessboard_demo                     # a chessboard with a king piece
```

- Kojiro is my custom chess engine built from scratch which can be found [here](https://github.com/Babak-SSH/Kojiro/blob/main/).

## `chess demo`
Showcasing the piece movement by moving a king piece one square at a time through a row.

**Usage:**
```bash
ros2 launch chessaton_chess_manager chess_demo.launch.py
```

## `chess`
starts a chess game and plays both sides.

**Usage:**
```bash
ros2 launch chessaton_chess_manager chess_robot.launch.py engine:=kojiro
```
- if perfection is preferred, other chess engines such as stockfish could be used :) , just put the executable file in ./src/engines and change the engine parameter in the command.

|![](../assets/openning_chess_robot.gif)<br>e2e4-e7e5|![](../assets/castling_chess_robot.gif)<br>e1g1 (castling)|
|:-:|:-:|

## chess on real robot without simulation

**Usage:**
```bash
ros2 launch chessaton_chess_manager chess_robot.launch.py use_sim_time:=false ros2_control_plugin:=fake gazebo_sim:=false
```