# 2. Robot geometry

HexaShell's Cartesian tools use metres and degrees. The underlying device uses
joint radians, normalized grippers (0 closed, 1 open), and wxyz quaternions; the
adapter handles that conversion. World z points up.

Base and flange poses are measured by the device. Robot state and Cartesian motion
targets use HexaShell's grasp point, 0.145 m beyond the link6 flange. The flange
reported by the device is not the fingertip. Fingers extend beyond the grasp point.

Three RGB cameras show the head and two wrists. Pixel coordinates are (column,
row), from the top left. `robot.camera(cam)` gives the device's actual calibrated
camera, including its pose and intrinsic matrix; wrist cameras move with link6.

The interface does not reveal scene geometry or table height. No fixed table plane
is enforced in Harbor motions. Check surfaces from RGB and multiple calibrated
views before moving, especially in tasks with elevated or lower platforms. Use
small motions and inspect contact feedback; the planner cannot avoid an unmeasured
surface for you.
