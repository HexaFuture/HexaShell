# 5. Acting

**Program one short, observable phase in one cell.** Group measurements and reuse a helper for
repeated checks. Branch on motion results. Stop the sequence on unexpected contact, a failed
check or uncertain clearance. Print the readings and request a fresh view with `robot.look()`
before deciding how to proceed. Never loop over physical attempts. Keep the other arm clear throughout each move.

When using `robot.goto(..., dry_run=True)`, try the most promising distinct paths first.
Check scene clearance separately. Stop once a safe, feasible path meets the task constraints.
If none qualifies, stop and reassess.

Grasp in small, observable stages: open and move above the object, descend, close, check the opening and holding, lift, confirm the object moves with the hand, move above the target, descend, open, back away. An ordinary motion holds its final pose, and later cells can carry on from it. Several motions can run in one cell, but check the return values at key steps such as grasping and releasing.

URAI uses the original IK, joint/table/self/inter-arm collision checks, time scaling and local 50 Hz execution. There is no general collision-planning guarantee against arbitrary scene objects; lift above visible obstacles before moving across. When a line is refused, read the reason and choose a new target or intermediate point instead of repeating the same unreachable parameters. An explicit swing allows a curved path, and you must make sure the space around it is clear yourself.

Do not copy ARX X5 joint values, table heights, grasp offsets, gripper fits or step counts. Omit the angles to keep an object's orientation; changing the angles rotates the object and the wrist camera. The other arm takes part in URAI's checks even when it does not move. Use robot.both when both arms have to travel, or one travels while the other opens or closes, and together=True when the two hands hold one thing; near objects, where you need to see one result before the next motion, move one arm at a time. home keeps the gripper and may carry an object back to the start; when it must be released, put it down and open the gripper explicitly first.
