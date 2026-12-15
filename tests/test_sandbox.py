"""The cell sandbox holds: no files outside the workspace, no network, no processes, no signals.

Run: ``python tests/test_sandbox.py`` in the policy environment.
"""

from __future__ import annotations

import dataclasses
import importlib
import json
import multiprocessing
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
from hexashell.robot import results  # noqa: E402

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


def test_the_host_reads_only_the_workers_messages():
    """Bytes written by hand.  Each must raise, and not as EOFError or OSError: those say that the worker is gone."""
    def written(*message, arrays=(), data=b""):
        return json.dumps([{"tuple": list(message)}, arrays]).encode() + b"\n" + data

    def call(arg, **more):
        return written("call", 1, "goto", {"tuple": [arg]}, {"dict": []}, **more)

    def picture(**fields):
        fields = {"cams": {"list": ["head"]}, "what": "the head", "notes": {"list": []}, **fields}
        return {"hexashell.robot.results.Picture": fields}

    assert _heard(call(picture())) == ("call", 1, "goto", (results.Picture(["head"], "the head"),), {})
    assert _heard(call({"array": 0}, arrays=[["uint8", [2]]], data=b"ab"))[3][0].tolist() == [97, 98]
    for data in (
            # no message
            pickle.dumps(("done", "", None, False, 0.0)), b"", b"\n", b"{}\n", b"[null, []]\n", b"no JSON\n",
            b'["done", []]\n', written(), written("ready", 1), written("done", "", "", 1, 0.0), written("more", 1),
            written("call", 1, "goto", {"list": []}, {"dict": []}),
            written("call", 1, None, {"tuple": []}, {"dict": []}),
            b'[{"tuple": ["call", 1, "goto", ' + b'{"list": [' * 5000 + b"]}" * 5000 + b', {"dict": []}]}, []]\n',
            # nothing the host knows
            call([1]), call({}), call({"tuple": [], "list": []}), call({"tuple": 1}),
            call({"dict": [[{"list": []}, 1]]}), call({"object": []}), call({"slice": [1]}),
            call({"hexashell.robot.results.NotFound": ["x"]}),
            call({"hexashell.robot.results.np": []}), call({"hexashell.robot.proxy.Robot": {}}),
            call({"hexashell.robot.results.Picture": {"what": "?"}}), call({"hexashell.robot.results.Picture": [1]}),
            # no numbers, or not as many
            call({"array": 0}), call(picture(what={"array": 0})), call({"number": ["object", 1]}),
            call({"number": ["int8", {}]}), call(1, arrays=[["object", [1]]], data=bytes(8)),
            call(1, arrays=[["V8", [1]]], data=bytes(8)), call(1, arrays=[["float64", [2]]], data=bytes(15)),
            call(1, arrays=[["float64", [-1]]], data=bytes(8)), call(1, arrays=[["uint8", [-2, -4]]], data=bytes(8)),
            call(1, arrays=[["float64", [1 << 61]]], data=bytes(8)), call(1, arrays=[["uint8", [2.0]]], data=bytes(8)),
            call(1, arrays=[["uint8", "ab"]], data=bytes(8))):
        try:
            got = _heard(data)
        except (EOFError, OSError) as exc:
            raise AssertionError(data[:200]) from exc
        except Exception:  # noqa: BLE001 - the host kills the worker whatever it is
            continue
        raise AssertionError(f"{data[:200]} gives {got!r}")


def _heard(data: bytes) -> tuple:
    """What the host makes of these bytes from the worker."""
    ours, theirs = multiprocessing.Pipe()
    theirs.send_bytes(data)
    return wire.recv_untrusted(ours)


def test_a_worker_whose_message_is_refused_is_replaced():
    """The host goes on with a new process."""
    read = wire.recv_untrusted

    def refuse(conn):
        read(conn)
        raise ValueError("not one of its messages")

    kernel = Kernel(Path(tempfile.mkdtemp(prefix="hexashell-sandbox-")) / "workspace", lambda name, args, kwargs: None,
                    cpu_s=20, idle_s=30)
    try:
        kernel.start()
        wire.recv_untrusted = refuse
        answer = kernel.run("print(1 + 1)")
        assert "does not accept" in answer.error and answer.restarted, answer
        wire.recv_untrusted = read
        assert kernel.run("print(1 + 1)").output == "2\n"
    finally:
        wire.recv_untrusted = read
        kernel.close()


def test_the_arguments_of_a_call_arrive_as_they_were():
    """Types too: the hosts tell a True from a 1.0, a list of points from an array, an outline from an object."""
    numbers = [np.dtype(t).type for t in "?bhilBHILefd"]
    arrays = [a.astype(t) for t in numbers for a in (np.arange(6).reshape(2, 3), np.array(1), np.zeros((0, 3)))]
    arrays += [np.arange(6.0).reshape(2, 3).T, np.arange(10.0)[::-3], np.full((2, 2), np.nan)]
    plain = [None, True, False, 0, -7, 1 << 80, 0.1, -0.0, float("inf"), float("nan"), "", "a\tb\n\u4e2d\ud800\x00"]
    nested = [(), [], {}, set(), (1, [2, (3.0, {"a": (None,), 4: [], (5, "b"): {6}})]), frozenset({7, "c"})]
    values = plain + nested + [t(1) for t in numbers] + arrays + [_example(t) for t in _result_types()]
    got = wire.unpack(wire.pack(values))
    assert len(numbers) == len({t.__name__ for t in numbers}) == len(wire._NUMBERS)
    for value, back in zip(values, got, strict=True):
        assert _same(value, back), (value, back)
    assert all(a.flags.writeable and a.flags.aligned and a.base is None for a in got if isinstance(a, np.ndarray))


def test_what_is_made_from_a_known_type_arrives_as_that():
    import collections
    import enum

    import cv2

    for value, back in (
            (collections.namedtuple("pair", "x y")(0.5, 2), (0.5, 2)), (enum.IntEnum("way", "up down").down, 2),
            (collections.OrderedDict(a=1), {"a": 1}), (collections.Counter("aab"), {"a": 2, "b": 1}),
            (cv2.Mat(np.array([[1, 2]])), np.array([[1, 2]])), (np.arange(3.0).astype(">f8"), np.arange(3.0)),
            (np.str_("head"), "head"), (np.array(["head", "left_wrist"]), ["head", "left_wrist"]),
            (np.array([0.5, None], object), [0.5, None])):
        assert _same(wire.unpack(wire.pack(value)), back), value


def test_a_call_refuses_the_rest_in_the_cell():
    """An error like any other in the cell: nothing is sent, and its variables are kept."""
    calls = []
    kernel = Kernel(Path(tempfile.mkdtemp(prefix="hexashell-sandbox-")) / "workspace",
                    lambda name, args, kwargs: calls.append(name), cpu_s=20, idle_s=30)
    try:
        answer = kernel.run("""class Own: pass
loop = []; loop.append(loop)
for value in (Own(), len, (n for n in [1]), {}.values(), range(3), 1j, b"b", np, np.zeros(2, complex), ValueError("no"),
              loop, np.broadcast_to(False, (1 << 30,))):
    try:
        robot.goto("left", value)
    except Exception as exc:
        print(type(exc).__name__, end=" ")
robot.home()""")
        assert answer.output == "TypeError " * 10 + "RecursionError ValueError " and calls == ["home"], answer
        assert not answer.restarted and kernel.run("print(len(loop))").output == "1\n"
    finally:
        kernel.close()


def test_a_long_error_is_cut():
    kernel = Kernel(Path(tempfile.mkdtemp(prefix="hexashell-sandbox-")) / "workspace", lambda name, args, kwargs: None)
    try:
        answer = kernel.run("kept = 1\nraise ValueError('\\ud800' * (64 << 20))")
        assert "ValueError: " in answer.error and not answer.restarted and kernel.run("print(kept)").output == "1\n"
    finally:
        kernel.close()


def _result_types() -> list[type]:
    """Every type that a robot call of RoboDojo or of another benchmark answers with."""
    modules = [importlib.import_module(name) for name in ("hexashell.robot.results", "hexashell.benches.results")]
    return [found for module in modules for found in vars(module).values()
            if isinstance(found, type) and found.__module__ == module.__name__ and not issubclass(found, Exception)]


def _example(cls: type):
    if not dataclasses.is_dataclass(cls):  # the lists and the dict that print themselves
        return cls({"head": np.zeros((2, 2))} if issubclass(cls, dict) else ["one"])
    values = (np.arange(3.0), np.ones((2, 2), bool), np.float32(0.5), 7, "text", None, {"left": (1.0, 2.0)}, [True])
    example = cls.__new__(cls)
    vars(example).update({f.name: values[i % len(values)] for i, f in enumerate(dataclasses.fields(cls))})
    return example


def _same(a, b) -> bool:
    if type(a) is not type(b):
        return False
    if isinstance(a, np.ndarray):
        return a.dtype == b.dtype and a.shape == b.shape and a.tobytes() == b.tobytes()
    if dataclasses.is_dataclass(a):
        return _same(vars(a), vars(b))
    if isinstance(a, dict):
        return _same(list(a.items()), list(b.items()))
    if isinstance(a, (tuple, list)):
        return len(a) == len(b) and all(map(_same, a, b))
    if isinstance(a, (set, frozenset)):
        return sorted(map(repr, a)) == sorted(map(repr, b))
    return repr(a) == repr(b)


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
        assert _same(back, [_example(t) for t in types])
    finally:
        kernel.close()


def test_robocoliseums_own_types_reach_the_cell():
    """They are defined beside its host: the confined worker loads those modules when the first one arrives.  A later
    call takes one as the type it is made from."""
    from hexashell.benches.robocoliseum import dexterous, host, motion

    types = [dexterous.HandStatus, motion.GripperStatus, host.TaskStages, host.Waited, dexterous.Hand]

    def dispatch(name, args, kwargs):
        return [_example(t) for t in types] if name == "give" else [type(a).__name__ for a in args]

    kernel = Kernel(Path(tempfile.mkdtemp(prefix="hexashell-sandbox-")) / "workspace", dispatch, cpu_s=60, idle_s=60,
                    proxy="hexashell.benches.robocoliseum.proxy")
    try:
        answer = kernel.run("own = robot._call('give', (), {})\nprint(*(type(x).__name__ for x in own))\n"
                            "print(*robot._call('take', own[:4], {}))")
        assert answer.output == " ".join(t.__name__ for t in types) + "\nArmStatus ArmStatus TaskInfo Waited\n", answer
    finally:
        kernel.close()


if __name__ == "__main__":
    for test in [value for name, value in list(globals().items()) if name.startswith("test_")]:
        test()
    print("ok")
