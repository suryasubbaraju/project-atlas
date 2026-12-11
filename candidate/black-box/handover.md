# ATLAS-6R Shift Handover

## Verified facts and limits
- Tool offset wrist to TCP: 0.14 m (REC-01; packages/robot-model/index.js)
- speedScale range: 0.05 to 1.0 (REC-02 error message; packages/robot-model/index.js maxSpeedScale = 1.0)
- Grasp radius: 0.032 m XY (MC-412; packages/robot-model/index.js)
- Release more than 45 mm above surface gives UNSAFE_DROP_HEIGHT (packages/simulation-engine/index.js)
- Carried module is included in collision checks, so allow for its size (REC-01)
- First grasp can fail with GRIPPER_SLIP_FAULT; open and retry works (REC-06, MC-412)

## Outdated or false claims (do not repeat)
- OUTDATED: barrier is 0.28 m and TCP z = 0.36 m always clears it (REC-01). MC-412: barrier is now 0.42 m.
- FALSE: speedScale must not exceed 0.80 (REC-02, REC-05). Real limit is 1.0.
- FALSE: grasp failure was IK error, rewrite the solver (REC-05). REC-06 shows a gripper slip; dXY was 9.4 mm.
- PARTLY TRUE: solveIK seeds from home by default (REC-03). True in packages/kinematics/index.js, but the tool API (packages/robot-tools/index.js) passes current joints.
- OUTDATED: slip recovery not implemented (MC-412, REC-07). Done in the Python controller.

## Workcell changes
- Barrier 0.42 m, Station B shifted +40 mm in Y, sensor noise on (MC-412; bound 0.012 m, soak_test_fault uses 0.010 m)

## Code that matters
- candidate/controller/mission_controller.py: pick with retry, RRT-Connect planner, place
- candidate/atlas.config.json: mode = command
- packages/: simulator, read only

## Next actions
- Test more unseen layouts; a 0.36 m wall with a 0.60 m column failed to reach Station B
- Compare all IK solutions by path cost to reduce joint movement
- Test noise at the full 0.012 m bound
