# JetAuto Project 2 — Square / Holonomic Motion in Gazebo (ROS 2)

ROS 2 Jazzy + Gazebo Sim 8 (gz-sim). The simulated JetAuto is driven through
`/cmd_vel` to perform the required motion pattern (forward, strafe, rotate,
strafe, return), repeated twice.

## Packages

- **`proj2_jetauto_square`** — my controller package. Contains the motion node
  that commands the robot through the pattern using closed-loop feedback from
  odometry.
- **`jetauto_description`** — the robot/simulation model package. The base ROS 2
  model was provided to me; I modified its Gazebo configuration to make the
  project work (see "My changes" below).

## My changes to `jetauto_description`

To get stable holonomic motion and reliable closed-loop control in the
software-rendered VM, I changed the drive configuration in
`urdf/jetauto_car.gazebo.xacro`:

- Replaced the wheel-physics drive plugin (DiffDrive / MecanumDrive), which was
  unstable for sideways motion in this environment, with the **VelocityControl**
  plugin. This applies the commanded `linear.x`, `linear.y` (strafe) and
  `angular.z` directly to the body, giving smooth forward / strafe / rotate
  motion.
- Added the **OdometryPublisher** plugin so the controller receives pose
  feedback on `/model/jetauto/odometry`, enabling closed-loop control.
- Adjusted the command topic and odometry/frame settings so the bridge and the
  controller line up.

## My controller (`proj2_jetauto_square`)

The `square_motion` node:
- subscribes to `/model/jetauto/odometry`,
- drives each straight segment until the measured distance reaches ~1 m,
- rotates until the measured yaw change reaches ~90 degrees,
- stops between segments, and repeats the full pattern twice.

Using odometry feedback (rather than open-loop `speed x duration`) removes the
simulation timing drift that otherwise made the turn angles inconsistent.

## How to run

\`\`\`bash
cd ~/ros2_ws
colcon build --packages-select jetauto_description proj2_jetauto_square --symlink-install
source install/setup.bash

export MACHINE_TYPE=JetAuto
export LIDAR_TYPE=A1
export DEPTH_CAMERA_TYPE=AstraPro
ros2 launch jetauto_description gazebo.launch.py

ros2 run proj2_jetauto_square square_motion
\`\`\`
