# 🦾 6-DOF Industrial Robotic Arm Pick-and-Place (ROS 2 Jazzy + MoveIt 2)

An industrial 6-Axis (**UR5e**) robotic arm pick-and-place simulation built in **ROS 2 Jazzy** and **Rviz2**, demonstrating Forward/Inverse Kinematics, Coordinate Frame transformations (`base_link` vs `tool0` TCP), and smooth joint-space trajectory execution.

## ⚙️ Key Capabilities
- **6-DOF Kinematic Control:** Real-time joint trajectory control across Shoulder, Elbow, and 3-Axis Spherical Wrist (`shoulder_pan`, `shoulder_lift`, `elbow`, `wrist_1`, `wrist_2`, `wrist_3`).
- **Pick-and-Place Cycle:** Automated 5-stage industrial cycle (`IK Solving` -> `Grasping Payload` -> `Arc Trajectory Transfer` -> `Target Placement` -> `Homing`).
- **Frame & Path Visualization:** Live TF frames (`base_link` & TCP), End-Effector trajectory path (`/ee_trajectory`), and RViz status markers.

## 🚀 Quick Run
```bash
ros2 launch ur_description view_ur.launch.py ur_type:=ur5e &
python3 pick_place_6dof.py
```
