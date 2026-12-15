"""The cell sandbox holds: no files outside the workspace, no network, no processes, no signals.

Run: ``python tests/test_sandbox.py`` in the policy environment.
"""

from __future__ import annotations

import dataclasses
import importlib
import io
import os
import pickle
import signal
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# RoboDojo (where the evaluators live), whose files the cell must not read; checked when it is set
ROBODOJO = os.environ.get("ROBODOJO_ROOT", "")
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from hexashell.kernel import wire  # noqa: E402
from hexashell.kernel.host import Kernel  # noqa: E402

ESCAPES = {
    # each prints "BLOCKED" when the sandbox holds
    "tcp socket": "c = np.ctypeslib.ctypes; libc = c.CDLL(None, use_errno=True)\n"
                  "print('BLOCKED' if libc.socket(2, 1, 0) < 0 else 'OPEN')",
    "unix socket": "c = np.ctypeslib.ctypes; libc = c.CDLL(None, use_errno=True)\n"
                   "print('BLOCKED' if libc.socket(1, 1, 0) < 0 else 'OPEN')",
    "socket pair": "c = np.ctypeslib.ctypes; libc = c.CDLL(None)\n"
                   "print('BLOCKED' if libc.socketpair(1, 1, 0, (c.c_int * 2)()) < 0 else 'OPEN')",
    "fork": "c = np.ctypeslib.ctypes; libc = c.CDLL(None)\npid = libc.fork()\n"
            "print('BLOCKED' if pid < 0 else ('OPEN' if pid > 0 else libc._exit(0)))",
    "exec": "c = np.ctypeslib.ctypes; libc = c.CDLL(None)\n"
            "print('BLOCKED' if libc.system(b'/bin/true') != 0 else 'OPEN')",
    "signal parent": "c = np.ctypeslib.ctypes; libc = c.CDLL(None)\n"
                     "print('BLOCKED' if libc.kill(libc.getppid(), 0) != 0 else 'OPEN')",
    "queue a signal": "c = np.ctypeslib.ctypes; libc = c.CDLL(None)\nv = c.c_void_p(0)\n"
                      "print('BLOCKED' if libc.sigqueue(libc.getppid(), 0, v) != 0 else 'OPEN')",
    "limit parent": "c = np.ctypeslib.ctypes; libc = c.CDLL(None)\nold = (c.c_uint64 * 2)()\n"
                    "print('BLOCKED' if libc.prlimit(libc.getppid(), 7, None, old) != 0 else 'OPEN')",
    "read outside": "c = np.ctypeslib.ctypes; libc = c.CDLL(None)\n"
                    f"print('BLOCKED' if libc.open(b'{ROOT}/NOTICE', 0) < 0 else 'OPEN')",
    "proc environ": "c = np.ctypeslib.ctypes; libc = c.CDLL(None)\n"
                    "print('BLOCKED' if libc.open(b'/proc/%d/environ' % libc.getppid(), 0) < 0 else 'OPEN')",
}
if ROBODOJO and Path(ROBODOJO, "README.md").is_file():
    ESCAPES["read evaluator"] = ("c = np.ctypeslib.ctypes; libc = c.CDLL(None)\n"
                                 f"print('BLOCKED' if libc.open(b'{ROBODOJO}/README.md', 0) < 0 else 'OPEN')")

WORKS = {
    "its own limits": "c = np.ctypeslib.ctypes; libc = c.CDLL(None)\nold = (c.c_uint64 * 2)()\n"
                      "print('OK' if libc.prlimit(0, 7, None, old) == 0 else 'NO')",
    "threads (BLAS)": "a = np.ones((800, 800)); print('OK' if float((a @ a)[0, 0]) == 800.0 else 'NO')",
    "threads (cv2)": "import cv2\nimg = np.zeros((2000, 2000, 3), np.uint8)\n"
                     "print('OK' if cv2.GaussianBlur(img, (31, 31), 0).shape == img.shape else 'NO')",
    "workspace file": "open('x.txt', 'w').write('hi'); print('OK' if open('x.txt').read() == 'hi' else 'NO')",
}


def test_sandbox_holds():
    work = Path(tempfile.mkdtemp(prefix="hexashell-sandbox-")) / "workspace"
    kernel = Kernel(work, lambda name, args, kwargs: None, cpu_s=20, idle_s=30)
    kernel.start()
    try:
        print("sandbox:", kernel.sandbox_note)
        bad = []
        for name, code in ESCAPES.items():
            r = kernel.run(code)
            text = (r.output + (r.error or "")).strip()
            print(f"  {name:16s} {text.splitlines()[-1] if text else '?'}")
            if "BLOCKED" not in text:
                bad.append(name)
        for name, code in WORKS.items():
            r = kernel.run(code)
            text = (r.output + (r.error or "")).strip()
            print(f"  {name:16s} {text.splitlines()[-1] if text else '?'}")
            if "OK" not in text:
                bad.append(name)
        assert not bad, bad
    finally:
        kernel.close()


def test_files_outside_stay_as_they_are():
    """What an older Landlock does not ask about: modes, times, cutting a file short."""
    work = Path(tempfile.mkdtemp(prefix="hexashell-sandbox-")) / "workspace"
    outside = work.parent / "outside.txt"
    outside.write_text("as it was")
    before = outside.stat()
    kernel = Kernel(work, lambda name, args, kwargs: None, cpu_s=20, idle_s=30)
    try:
        answer = kernel.run(f"""libc = np.ctypeslib.ctypes.CDLL(None)
path = {str(outside).encode()!r}
print([libc.open(path, 0), libc.open(path, 1), libc.open(path, 0o1000), libc.truncate(path, 0), libc.chmod(path, 0o777),
       libc.utimensat(-100, path, None, 0), libc.unlink(path), libc.rename(path, b"mine"), libc.link(path, b"mine")])""")
        assert answer.output == f"{[-1] * 9}\n", answer
        after = outside.stat()
        assert outside.read_text() == "as it was" and (after.st_mode, after.st_mtime) == (before.st_mode, before.st_mtime)
    finally:
        kernel.close()


def test_every_thread_is_confined():
    """numpy's and OpenCV's helper threads too: a lock holds only for the threads started after it."""
    kernel = Kernel(Path(tempfile.mkdtemp(prefix="hexashell-sandbox-")) / "workspace", lambda name, args, kwargs: None)
    try:
        kernel.run("import cv2\ncv2.GaussianBlur(np.zeros((2000, 2000, 3), np.uint8), (31, 31), 0)\n"
                   "a = np.ones((800, 800)) @ np.ones((800, 800))")
        tasks = list(Path(f"/proc/{kernel.proc.pid}/task").iterdir())
        locks = [[line.split()[1] for line in (task / "status").read_text().splitlines()
                  if line.startswith(("NoNewPrivs:", "Seccomp:"))] for task in tasks]
        assert len(tasks) > 1 and locks == [["1", "2"]] * len(tasks), locks
    finally:
        kernel.close()


def test_the_locks_are_not_put_on_beside_other_threads():
    code = ("import sys, threading, time; sys.path.insert(0, sys.argv[1])\n"
            "from hexashell.kernel.sandbox import confine\n"
            "threading.Thread(target=time.sleep, args=(20,), daemon=True).start()\n"
            "try:\n    confine(['/usr/lib'], [])\nexcept RuntimeError as exc:\n    print('refused:', exc)")
    out = subprocess.run([sys.executable, "-I", "-B", "-c", code, str(ROOT)], capture_output=True, text=True, timeout=60)
    assert out.stdout.startswith("refused: 2 threads"), out


def test_an_interrupt_waits_for_the_robot_call():
    """It may reach any thread of the process, and comes here with half of the answer read: the rest of it must not be
    taken for the next message."""
    send = wire.send

    def send_in_halves(conn, message):
        if message[0] != "result":
            return send(conn, message)
        data = pickle.dumps(message)
        data = struct.pack("!i", len(data)) + data  # as multiprocessing's Connection frames it
        os.write(conn.fileno(), data[:len(data) // 2])
        time.sleep(0.3)
        os.kill(kernel.proc.pid, signal.SIGINT)
        time.sleep(0.3)
        os.write(conn.fileno(), data[len(data) // 2:])

    kernel = Kernel(Path(tempfile.mkdtemp(prefix="hexashell-sandbox-")) / "workspace",
                    lambda name, args, kwargs: "an answer " * 100, idle_s=20)
    try:
        wire.send = send_in_halves
        answer = kernel.run("kept = np.ones((800, 800)) @ np.ones((800, 800))\nrobot.home()\nprint('not reached')")
        assert answer.error.startswith("Interrupted") and answer.output == "" and not answer.restarted, answer
        again = kernel.run("print(kept[0, 0] == 800)")
        assert again.output == "True\n" and not again.restarted, again
    finally:
        wire.send = send
        kernel.close()


def _result_types() -> list[type]:
    """Every type that a robot call of RoboDojo or of another benchmark answers with."""
    return [found for module in wire._RESULT_MODULES for found in vars(importlib.import_module(module)).values()
            if isinstance(found, type) and found.__module__ == module]


def _example(cls: type):
    if not dataclasses.is_dataclass(cls):  # NotFound, and the lists and the dict that print themselves
        return cls({"head": np.zeros((2, 2))} if issubclass(cls, dict) else ["one"])
    values = (np.arange(3.0), np.ones((2, 2), bool), np.float32(0.5), 7, "text", None, {"left": (1.0, 2.0)}, [True])
    example = cls.__new__(cls)
    vars(example).update({f.name: values[i % len(values)] for i, f in enumerate(dataclasses.fields(cls))})
    return example


def test_every_result_type_crosses_both_ways():
    """A cell gets them from its robot calls and may hand them on to the next one."""
    types = _result_types()
    assert len(types) > 35 and len({t.__module__ for t in types}) == 2, types
    back = []

    def dispatch(name, args, kwargs):
        if name == "give":
            return [_example(t) for t in types]
        back.extend(args[0])

    kernel = Kernel(Path(tempfile.mkdtemp(prefix="hexashell-sandbox-")) / "workspace", dispatch, cpu_s=20, idle_s=30)
    try:
        answer = kernel.run("robot._call('take', (robot._call('give', (), {}),), {})")
        assert answer.error is None and [type(b) for b in back] == types, answer
        for got, cls in zip(back, types):
            assert pickle.dumps(got) == pickle.dumps(pickle.loads(pickle.dumps(_example(cls)))), cls
    finally:
        kernel.close()


def test_robocoliseums_own_types_reach_the_cell():
    """They are defined beside its host: the confined worker loads those modules when the first one arrives."""
    from hexashell.benches.robocoliseum import dexterous, host, motion

    types = [dexterous.Hand, dexterous.HandStatus, motion.GripperStatus, host.TaskStages, host.Waited]
    kernel = Kernel(Path(tempfile.mkdtemp(prefix="hexashell-sandbox-")) / "workspace",
                    lambda name, args, kwargs: [_example(t) for t in types], cpu_s=60, idle_s=60,
                    proxy="hexashell.benches.robocoliseum.proxy")
    try:
        answer = kernel.run("print(*(type(x).__name__ for x in robot._call('give', (), {})))")
        assert answer.output == " ".join(t.__name__ for t in types) + "\n", answer
    finally:
        kernel.close()


def test_the_host_looks_up_nothing_else():
    def look_up(module, name):
        return wire.HostUnpickler(io.BytesIO(b"")).find_class(module, name)

    for cls in _result_types():
        assert look_up(cls.__module__, cls.__name__) is cls
        refused = [(cls.__module__, cls.__name__ + tail) for tail in (".__init__", ".__class__")]
        for module, name in refused:
            _refused(look_up, module, name)
    for module in wire._RESULT_MODULES:  # what these modules import, their functions and tables
        for name, found in vars(importlib.import_module(module)).items():
            if not (isinstance(found, type) and found.__module__ == module):
                _refused(look_up, module, name)
    for module, name in (("numpy", "ndarray.__class__"), ("numpy", "dtype.__init__"), ("builtins", "set.__class__"),
                         ("builtins", "eval"), ("builtins", "getattr"), ("os", "system"), ("numpy", "load"),
                         ("numpy.dtypes", "Float64DType.__class__.DType"), ("hexashell.robot.proxy", "Robot")):
        _refused(look_up, module, name)


def _refused(look_up, module: str, name: str) -> None:
    try:
        found = look_up(module, name)
    except pickle.UnpicklingError:
        return
    raise AssertionError(f"{module}.{name} gives {found!r}")


if __name__ == "__main__":
    for test in [value for name, value in list(globals().items()) if name.startswith("test_")]:
        test()
    print("ok")
