# Gazebo Harmonic

Onyx targets Gazebo Harmonic (Gazebo Sim 8) and ROS 2 Humble. Source your
working Harmonic-compatible ROS-Gazebo environment, then launch from the
repository root:

```bash
./run
```

This starts Gazebo, Onyx, the sensor and command bridges, and RViz. In a
second terminal, source the same ROS 2 and Harmonic `ros_gz` environment
used to start the simulation, then source this workspace and run:

RViz opens with Image displays for the front, turret-aiming, and rear cameras.
Their image topics are `/front_cam/image`, `/aiming_cam/image`, and
`/rear_cam/image`; the corresponding camera calibration topics are
`/front_cam/camera_info`, `/aiming_cam/camera_info`, and
`/rear_cam/camera_info`.

```bash
source /opt/ros/humble/setup.bash
source /path/to/your/ros_gz_harmonic_overlay/install/setup.bash
source /path/to/onyx/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Drive with the keys shown by teleop. The turret accepts yaw and pitch targets
in radians on `/turret/yaw/cmd` and `/turret/pitch/cmd`.

The sliding door moves back and forth automatically between its joint limits.
It accepts a velocity command in meters per second on `/sliding_door/cmd_vel`:
positive values set its speed toward +Y, negative values set its speed toward
-Y, and zero pauses it. After a nonzero command, it automatically reverses at
each end. The model limits the speed to 0.2 m/s. For example:

```bash
ros2 topic pub --once /sliding_door/cmd_vel std_msgs/msg/Float64 \
  '{data: 0.2}'
```

The `WaterPhysics` Gazebo system applies buoyancy and hydrodynamic drag to the
rover chassis only while its footprint overlaps the configured water region in
`worlds/tekno_world.sdf`. It uses the region's waterline and bottom, so the
rover receives no water forces on dry parts of the course.
