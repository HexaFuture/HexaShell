# 4. Seeing and measuring

`robot.look('all', tile=True)` shows the three RGB views. Use a head-camera crop
and zoom to inspect small details; coordinates remain full-image pixels.
`robot.camera(cam)` and `robot.to_pixel(xyz, cam)` use the public calibration.

There is no depth image. To locate a point in 3D, match it in two camera views
with `robot.to_world(cam, pixel, pair=(other_cam, other_pixel))`, or provide an
explicit visually established height with `z=`. With no perception service,
omitting both z and pair is refused rather than silently assuming a table plane.

When the run has a SAM3 perception service, `robot.find` and `robot.measure` offer
HexaShell's normal RGB segmentation and multiview measurements. Without that
service, use pictures, camera geometry and manual pixel matches. Never treat a
nominal table height or a single-view estimate as measured ground truth.

After motion, look again. Reading cameras or state consumes no simulation time.
To see a conveyor, timer or animation advance, call `robot.wait(n)` and then look.
