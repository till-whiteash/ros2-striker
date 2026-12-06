# ROS 2 Striker

A RoboCup-style soccer striker in ROS 2 Humble. The robot **sees the ball with a camera, works out where
it is on the field, decides what to do with a behaviour tree, and walks behind the ball to shoot at goal.**

![Striker demo: the robot finds the ball, circles behind it, lines up and scores](docs/demo.gif)

*Top-down view of the simulator (played at 2x speed). Blue: robot, with its camera's field of view. Orange: ball.*
In a 2-minute headless run the striker scored **12 goals from 12 kicks**, with no kicks going out of play.

## How it works

```mermaid
flowchart LR
  sim["striker_sim<br/>field_sim"] -- "/camera/image_raw" --> vis["striker_vision<br/>ball_detector"]
  vis -- "/ball_position<br/>(robot frame)" --> brain["striker_brain<br/>behaviour tree (C++)"]
  sim -- "/robot_pose" --> brain
  brain -- "/cmd_vel, /kick" --> sim
```

| Package | Language | What it does |
| --- | --- | --- |
| `striker_vision` | Python | Finds the ball in the camera image (HSV colour blob by default, or YOLO "sports ball" if `ultralytics` is installed) and projects the pixel onto the ground with a pinhole camera model (mount height + tilt) to get the ball position in metres, in the robot frame. |
| `striker_brain` | C++ | A [BehaviorTree.CPP](https://www.behaviortree.dev/) v4 tree ticked at 20 Hz. It searches for the ball, approaches a point behind it on the ball-goal line (circling round if it is on the wrong side), lines up and kicks. |
| `striker_sim` | Python | A lightweight 2D field (9 m x 6 m) with an omnidirectional walker, ball friction, kicking and goal detection. It renders the robot's camera view with the **same camera model** the detector uses, so no Gazebo is needed. |
| `striker_bringup` | Launch | One launch file and one shared parameter file for all three nodes. |

### The behaviour tree

The strategy lives in [`striker_brain/trees/striker.xml`](src/striker_brain/trees/striker.xml), so it can be changed without recompiling:

```
Fallback
├── Sequence                       play the ball
│   ├── BallVisible?
│   └── Fallback
│       ├── Sequence               shoot
│       │   ├── BallInKickRange?
│       │   ├── AlignedToGoal?     robot faces the goal and the ball is on that line
│       │   └── KickBall
│       └── ApproachBehindBall     approach / circle round / line up
└── SearchBall                     turn on the spot until the ball is seen
```

### Seeing the ball: pixel → metres

The camera sits 0.55 m up, pitched 35° down. For the pixel at the centre of the ball, the detector casts a ray
through the lens and intersects it with the plane `z = ball radius`
([`camera_model.py`](src/striker_vision/striker_vision/camera_model.py)). The unit tests check that projecting a
point and casting it back gives the same point.

## Run it

Needs Ubuntu 22.04 with ROS 2 Humble.

```bash
sudo apt install ros-humble-behaviortree-cpp ros-humble-cv-bridge python3-opencv
git clone https://github.com/till-whiteash/ros2-striker.git ~/striker_ws && cd ~/striker_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch striker_bringup striker.launch.py
```

Watch it with `ros2 run rqt_image_view rqt_image_view` and pick `/field_view` (top-down), `/camera/image_raw`
(what the robot sees) or `/vision/debug` (the detection). `ros2 topic echo /striker/state` shows which behaviour is
running.

Options:

```bash
ros2 launch striker_bringup striker.launch.py detector:=yolo           # needs: pip install ultralytics
ros2 launch striker_bringup striker.launch.py record_dir:=/tmp/frames  # save frames, then:
python3 scripts/make_gif.py /tmp/frames docs/demo.gif 40
```

Tests (5 gtest cases for the C++ geometry, 10 pytest cases for the camera model and detector):

```bash
colcon test --packages-select striker_brain striker_vision && colcon test-result --verbose
```

## Next steps

- Swap the simulator for a real robot: the brain only needs `/ball_position`, `/robot_pose` and a walk engine
  that takes `/cmd_vel`.
- Localisation from field lines (particle filter) instead of the simulator's ground-truth pose.
- Team play: broadcast each robot's ball estimate over UDP (RoboCup rules: under 512 bytes per message, port
  10000 + team id) and pick a striker by who is closest to the ball.
- Train a YOLO model on RoboCup ball images and compare it with the HSV detector.

## License

MIT
