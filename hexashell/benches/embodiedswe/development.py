"""Run by the container's Python as a development probe. No grader imports."""

from __future__ import annotations


def main():
    import json
    import os
    import signal
    import sys
    from pathlib import Path

    protocol = json.loads(Path("/task/protocol.json").read_text())
    seed = int(sys.argv[1])
    try:
        import pinocchio  # noqa: F401 - load before AppLauncher for Pink
    except ImportError:
        pass
    from isaaclab.app import AppLauncher

    # Newton needs an active Kit visualizer to update its deformable meshes.
    options = dict(enable_cameras=True, visualizer=["kit"]) if protocol["cameras"] else {}
    launcher = AppLauncher(headless=True, **options)
    # GNU timeout can signal Kit in the middle of a PhysX callback. Its
    # teardown then re-enters the callback and can hang or assert. This probe
    # owns no verdict to flush, so exit just as we do after a normal return.
    signal.signal(signal.SIGTERM, lambda *_: os._exit(124))
    import robobench
    from robobench.core.registries import ENVS

    robobench.discover()
    env = ENVS.get(protocol["preset"])().build(num_envs=protocol["num_envs"], seed=seed)
    env.reset(seed=seed)
    print("Development reset", protocol["preset"], seed, env.num_envs, flush=True)
    sys.path.insert(0, "/workspace/solution")
    from solve import solve

    solve(env)
    print("solve returned. No grading in this process.", flush=True)
    os._exit(0)  # Kit teardown can hang after the script is done.


if __name__ == "__main__":
    main()
