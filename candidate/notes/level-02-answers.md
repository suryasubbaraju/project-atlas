# Level 2 Answers

1. A single Markdown file, candidate/black-box/handover.md. It persists on disk, needs no tools, and separates verified facts from outdated or false claims with citations.

2. REC-02 says speedScale is capped at 0.80, but packages/robot-model/index.js has maxSpeedScale 1.0. REC-05 blames IK, but the REC-06 trace shows GRIPPER_SLIP_FAULT with dXY 9.4 mm.

3. Bottleneck: slow moves (speedScale 0.8 and 0.5) and a high hover. I used speedScale 1.0 and lowered hover from 0.14 m to 0.09 m. Average over 12 runs: time 8.10 s to 6.27 s (22.7% faster), path 2.43 m to 2.14 m, joint 10.10 rad to 10.07 rad, commands 10.5 to 10.83, 12/12 pass, 0 collisions.

4. Trade-off: lower hover leaves less vertical room above the stations, and full speed leaves no speed margin on real hardware. Some scenarios use more joint movement (inner block 9.80 to 12.69 rad).
