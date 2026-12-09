# %%
"""The HexaShell cell runtime supplies the robot proxy."""
# ruff: noqa: F821
robot.look('all', tile=True)
print(robot.camera('head'))
print(robot.state())

# %%
print(robot.goto('left', by=(0.005, 0, 0)))
robot.wait(3)
robot.look('all', tile=True)
