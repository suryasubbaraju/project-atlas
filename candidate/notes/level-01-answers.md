# Level 1 Answers

1. Python. The controller reads the scene at run time, tries a direct joint-space move, and if blocked plans with RRT-Connect, checking each segment with checkCollision, then removes extra waypoints.

2. Swept collision mattered most, because every arm link and the carried box must stay clear. In the inner rack scenario a 15 mm margin was just too large, so the controller falls back to 8 mm and 3 mm.

3. After closing, I check inspectGripper. On GRIPPER_SLIP_FAULT I open, lift, re-read the pose and retry. For sensor noise I average 5 readings.

4. Custom scenario: custom_two_walls.json (angled wall and short column, with noise and gripper slip). A taller wall (0.36 m) with a 0.60 m column could still break my solution. I verified myself that the validator passes all Level 1 checks with zero collisions.