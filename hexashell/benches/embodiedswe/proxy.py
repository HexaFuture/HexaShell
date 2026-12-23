"""Cell API for developing a program in the separate RoboBench agent container."""

from __future__ import annotations

from ...robot.proxy import RobotError  # noqa: F401


class Robot:
    def __init__(self, call):
        self._call = call

    def read(self, path, start=1, lines=180):
        """Return lines from a container text file, starting at 1. Relative paths use /workspace."""
        return self._call("read", (path,), dict(start=start, lines=lines))

    def write(self, path, text, *, append=False):
        """Write UTF-8 text below /workspace, creating parents. Use append=True for further chunks."""
        return self._call("write", (path, text), dict(append=append))

    def run(self, command, timeout_s=300):
        """Run Bash in /workspace. Return {'exit_code': int, 'output': str} with merged output (tail).
        The shell and any simulator are fresh each time. Exit 124 normally means timeout."""
        return self._call("run", (command,), dict(timeout_s=timeout_s))

    def test(self, seed=None, timeout_s=900):
        """Run solution/solve.py in a fresh development environment. Same result as run().
        Defaults to the first exported seed. This checks execution only. No grader is available."""
        return self._call("test", (), dict(seed=seed, timeout_s=timeout_s))

    def look(self, path):
        """Show a saved PNG or JPEG from the container after this turn. Return the original image size."""
        return self._call("look", (path,), {})

    def submit(self, note):
        """Freeze solution/ using the official submit command. Return its receipt or raise RobotError."""
        return self._call("submit", (note,), {})
