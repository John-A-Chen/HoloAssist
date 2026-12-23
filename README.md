# HoloAssist

See and control a real UR3e robot arm from a Meta Quest headset. A camera tracks tagged cubes, and the arm can pick them up on its own or under your control. It was a team project for Robotics Studio 2 at UTS.

**[Project website](https://john-a-chen.github.io/HoloAssist/)** · **[My write-up](https://john-a-chen.github.io/projects/holoassist.html)** · **[Full run guide](docs/run-guide.md)**

![System diagram](docs/media/system.svg)

Unity runs the headset, ROS 2 runs the robot, and a dashboard shows what is going on for everyone without a headset.

## Try it without a robot

You need Ubuntu 22.04 with ROS 2 Humble. The full package list is in [docs/depend.md](docs/depend.md).

```bash
git clone --recursive https://github.com/John-A-Chen/HoloAssist.git
cd HoloAssist/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
cd ..
./scripts/launch.sh
```

`--recursive` matters: without it the gripper driver will not build. With no robot address, the launcher uses a fake robot. With no camera, it uses simulated cubes.

## Use the real robot

1. Mount the camera, then calibrate it once: `./scripts/calibrate.sh --robot-ip <robot address>`
2. Load and run **External Control** on the robot's teach pendant.
3. Start everything: `./scripts/launch.sh --robot-ip <robot address>`

The launcher starts the camera tracking, motion planning and dashboard by default. Turn parts off with `--no-perception`, `--no-moveit`, `--no-rviz` or `--no-dashboard`.

**This moves a real arm.** Keep people clear and a hand on the physical E-stop. The dashboard's stop button is not a safety device.

## Use the headset

Open `Unity/My project` in Unity 6000.3.9f1. Set the ROS IP to the address the launcher prints, use port 10000, and press Play. The headset and computer must be on the same network.

## Where things are

```text
Unity/         headset app
ros2_ws/       ROS 2 packages: camera tracking, motion and robot drivers
scripts/       launch and calibration
dashboard/     monitoring and stop button
calibration/   calibration nodes
docs/          guides
ThirdParty/    other people's Unity packages
```

## More detail

- [Run guide](docs/run-guide.md): every mode, a start-up checklist and test commands
- [Camera tracking](docs/perception.md)
- [Pick and place](docs/moveit-pick-place.md)
- [Changes to the robot driver](docs/ur_onrobot_ros2_local_patches.md): needed only for `--fake-gripper`

## License

See [LICENSE](LICENSE).
