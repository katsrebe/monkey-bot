```
         .-.                 .-.
        /  /      .-.       /  /      .-.
       /  /      /  /      /  /      /  /
    _.'  /      /  /    _.'  /      /  /
  .'    /    _.'  /   .'    /    _.'  /
 /   _.'   .'    /   /   _.'   .'    /
_|_.'_____/___.'____|_.'______/___.'______
|  ____________________________________  |
| |                                    | |
| |        B A N A N A   Z O N E       | |
| |____________________________________| |
|________________________________________|
|________________________________________|
  |__|                              |__|
```

# monkey-bot v2

A robot monkey that finds bananas scattered around a field and carries them, one at a time, to the banana zone. 🍌

The first Monkey Bot, the maze one, lives in [monkey-bot](https://github.com/katsrebe/monkey-bot).

## Done so far

- [x] Lidar: it sees walls and obstacles all around it
- [x] Banana field: bananas scattered around and a banana zone

## Play

ROS 2 Jazzy and Gazebo Harmonic on Ubuntu 24.04.

```bash
git clone https://github.com/katsrebe/monkey-bot-v2.git ~/robotics/monkey_bot_v2_ws
cd ~/robotics/monkey_bot_v2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch rover_description field.launch.py
```

In a second terminal:

```bash
source ~/robotics/monkey_bot_v2_ws/install/setup.bash
ros2 run rover_description wasd_teleop.py
```

**W A S D** drive · **Space** stop · **V** switch camera · **F** free camera

## License

[MIT](LICENSE)
