# 5. Program and trials

Write solution/solve.py with an import-safe solve(env) function. The grader supplies the initialized environment. Advance it through the prescribed robot actions. Keep development setup and logging outside the deliverable.

robot.test(seed=None, timeout_s=900) starts a fresh development process, builds and resets the exported preset, imports your solution and calls it. It returns the same fields as robot.run. Inspect the output and exit code. A cold simulator start can take several minutes. For custom simulator experiments, write a .py file in /workspace and run it with robot.run. Long inline Python commands can crash Isaac Sim on startup.
