# 3. Container access

- print(robot.read(path, start=1, lines=180)) reads a portion of a text file.
- robot.write(path, text, append=False) creates or replaces a file in the workspace. Use append=True to add more. Keep each call below 100 KB.
- r = robot.run(command, timeout_s=300) runs Bash from /workspace. Print r["exit_code"] and r["output"]. The last 16000 bytes of combined output are returned. Redirect long logs to a workspace file for inspection.
- help(robot) lists calls. Use help(robot.test) for a method's details. A failed read, write or submission raises RobotError.
