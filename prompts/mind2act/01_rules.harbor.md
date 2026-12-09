# 1. Your job and the rules

Control the two ARX X5 arms through `python(code)`. The persistent Python session
contains `robot`, `np` and `math`. Print values to inspect them, and call
`robot.look(...)` to see pictures. Follow the live benchmark task instruction.

The environment uses only public HTTP device observations: RGB pictures, camera
calibration and robot state. There are no object truth poses, depth images, reset
or live scores. The official simulator checks the task and may stop during an
action. The next action reports that the episode has ended. Reading pictures alone
does not reveal whether the task is already complete.

Thinking, looking and measuring do not advance simulated time. Every control row
advances 1/30 second; `robot.wait(n)` holds the commanded pose for n rows. Use it to
observe moving objects or allow a physical process to develop. The server enforces
its own physical budget, which is not published by this interface.

`finish(status, summary)` ends your control. Harbor then finalizes the simulation
and obtains the official score. No extra 30-second holding period is added. If the
task needs to remain stable after release, explicitly wait and observe before
finishing. Preserve useful partial progress when further attempts would risk it.

Python cells may import numpy, math, cv2, json and similar computation modules.
They have no network, subprocesses or access outside their working directory.
