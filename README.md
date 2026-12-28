# 05. Kinematics Lab: Why Robots Get Lost

**Topic:** Kinematics | **Level:** Medium | **Type:** Simulation | **ROS 2 Humble, Ubuntu 22.04**

The maths that turns "go forward and turn" into left and right wheel speeds, and back. It then shows odometry drift when wheel sizes are 2-3% wrong.

<!-- Record your demo, save it as docs/media/p05_diff_drive_kinematics.gif, then remove this comment line and the one below:
![demo](../../docs/media/p05_diff_drive_kinematics.gif)
-->

## The idea in simple words

Push a shopping trolley: push both hands equally and it goes straight; push harder with the right hand and it turns left. Kinematics is the exact recipe. Odometry is counting your steps to guess how far you walked. If you think your step is a little longer than it is, after 1000 steps you are far from where you think.

## How it works

1. Inverse kinematics: robot speed to wheel speeds.
2. Forward kinematics: wheel speeds to robot speed.
3. Integrate the speed many times to get a position.
4. Do it twice, once with true sizes and once with wrong sizes, and compare.

The important lines (`kinematics.py`, shortened):

```python
left  = (v - w * separation / 2) / radius
right = (v + w * separation / 2) / radius
```

v = forward speed, w = turning speed. Learn these two lines by heart. They are used in most wheeled robots and come up in interviews.

## Install

From the main folder run `./install.sh` once for everything.

## Run the simulation

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch p05_diff_drive_kinematics demo.launch.py
```

Make the wheels perfect:

```bash
ros2 param set /odometry_lab radius_error 0.0
```

Run the maths tests:

```bash
colcon test --packages-select p05_diff_drive_kinematics && colcon test-result --verbose
```

**What you should see:** In RViz the green line (truth) and red line (odometry) start together and slowly move apart. The terminal prints the drift in cm.

## Later, in the real world

Real version: put the robot from project 15 on the floor, drive a 1 m square, and measure how far it ends from the start.

## Folder structure

```text
p05_diff_drive_kinematics/
├── launch
│   └── demo.launch.py
├── p05_diff_drive_kinematics
│   ├── __init__.py
│   ├── kinematics.py
│   └── odometry_lab.py
├── package.xml
├── resource
│   └── p05_diff_drive_kinematics
├── rviz
│   └── demo.rviz
├── setup.cfg
├── setup.py
└── test
    └── test_kinematics.py
```

## Record the demo

Record the two lines moving apart, then explain that this is why robots need SLAM.

## My results

_Fill this in after you run it: what worked, one number you measured, one problem you solved._

## Next step

Add wheel slip as random noise.
