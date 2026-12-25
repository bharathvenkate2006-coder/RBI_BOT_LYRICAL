# rbi_bot arm and gripper

    MoveIt -> arm_controller, gripper_controller (ros2_control) -> /arm_cmd -> safety node -> motors

The "hardware" of ros2_control only talks to the safety node, so the speed limit, the collision guard and the e-stop always apply, and
simulation and real robot use the same program.

```bash
ros2 launch rbi_bot_arm arm.launch.py sim:=true
```

Pick up a box 8 cm high at x 0.82 m, y 0.06 m in front of the robot, and put it down at 0.80, -0.24:

```bash
ros2 run rbi_bot_arm pick.py 0.82 0.06 0.08 0.80 -0.24
```

Bring the arm back to its driving pose, for example after an e-stop:

```bash
ros2 run rbi_bot_arm pick.py stow
```

- Reach: about 0.70 to 0.95 m in front. The gripper always points straight down: the arm has only 4 joints.
- Box: 2 to 9 cm wide along the robot's x direction. **You must give its place**: there is no box detection yet.
- MoveIt knows the robot, the floor and the box. It does not know racks or other things near the arm.
- After any problem the arm stops where it is and the job ends. It never goes on by itself after an e-stop.
- rbi_bot drives only with the arm in its driving pose (`drive_only_stowed` in `rbi_bot_base/config/safety.yaml`).
