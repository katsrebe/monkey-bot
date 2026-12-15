```
                  _
                 (_)
                  |
        .--.  ____|____  .--.
       ( () )/         \( () )
        '--' | (o) (o) | '--'
             |  .---.  |
             | ( ._. ) |
              \_'---'_/
          _______| |_______
         |                 |   .--.
         |   MONKEY  BOT   |  / _  \
         |_________________|_/ (_) |
          (@)           (@)    '--'
```

# monkey-bot

A small robot monkey that lives in a Gazebo maze and wants one thing: the banana. 🍌

Drive it through the maze and get the banana.

This is the first Monkey Bot. The second one, a banana collector, is [monkey-bot-v2](https://github.com/katsrebe/monkey-bot-v2).

<p align="center">
  <img src="docs/turntable.gif" width="320" alt="The robot, spinning">
  <img src="docs/drive.gif" width="420" alt="Driving circles in Gazebo">
</p>

```
                                                          .--.
                                                          |  |
                                                          |  |
                                                         /   /
                                                        /   /
   _                                                  ,'   /
  ( `.                                              ,'    /
   \  `.                                          ,'     /
    \   `-.                                    _,'      ;
     \     `-._                            _,-'   .    /
      `.       `--.._                _..--'     .'    /
        \     .      `--..______..--'        _.'     /
         `.    `-._                     __.-'      ,'
           `-.     `--.._______...---''          ,'
              `-._                            _,'
                  `--..__              __..--'
                         `--........--'
```

## Done so far

- [x] Build the robot (URDF), see it in RViz
- [x] Wheels, caster, collisions, inertia
- [x] Drive it in Gazebo with WASD, banana maze
- [x] Lidar: it sees the maze walls all around it

## Play

ROS 2 Jazzy and Gazebo Harmonic on Ubuntu 24.04.

```bash
git clone https://github.com/katsrebe/monkey-bot.git ~/robotics/rover_ws
cd ~/robotics/rover_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch rover_description maze.launch.py
```

In a second terminal:

```bash
source ~/robotics/rover_ws/install/setup.bash
ros2 run rover_description wasd_teleop.py
```

**W A S D** drive · **Space** stop · **V** switch camera · **F** free camera

## License

[MIT](LICENSE)
