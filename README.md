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

Right now you drive it. Soon it finds the banana on its own.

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

## Roadmap

- [x] Build the robot (URDF), see it in RViz
- [x] Wheels, caster, collisions, inertia
- [x] Drive it in Gazebo with WASD, banana maze
- [ ] Lidar: see the walls
- [ ] SLAM: map the maze
- [ ] Nav2: drive to the banana alone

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
