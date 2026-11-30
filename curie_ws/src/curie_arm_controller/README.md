# Curie Arm Hardware and Controllers
This package houses everything related to acutating and bringing up the arm, from the hardware components (dependent on `curie_hw_control`) required by position and velocity based controllers to launch files that initialize the controller manager alongside moveit2 and other auxiliary nodes.

The arm can be launched as follows:
```bash
ros2 launch curie_arm_controller arm.launch.py 
```