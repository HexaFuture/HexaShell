"""HexaShell cells for a model-free Harbor trial. Exercises the pipeline only."""

print(robot.read("/task/task.md"))
print(robot.run("ls /bench/robobench"))
robot.write("solution/solve.py", """def solve(env):
    print("HEXA_SOLVE_ENTERED", env.num_envs, flush=True)
""")
# %%
probe = robot.test()
print(probe["output"])
assert probe["exit_code"] == 0 and "HEXA_SOLVE_ENTERED" in probe["output"]
print(robot.submit("Pipeline smoke, reached solve(env) without moving"))
