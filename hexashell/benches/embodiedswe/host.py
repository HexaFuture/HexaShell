"""The only execution target for cell requests is the Harbor agent container."""

from __future__ import annotations

import base64
import io
import math
import shlex
import time
from pathlib import Path, PurePosixPath

import numpy as np
from PIL import Image

from ...kernel.host import CallFailed, Stop

DEVELOPMENT = Path(__file__).with_name("development.py").read_text()
MAX_IMAGE_BYTES = 8 * 1024 * 1024


def _text(value):
    if not isinstance(value, str) or "\0" in value:
        raise ValueError("Expected text without null bytes")
    return value


class Workspace:
    def __init__(self, execute, protocol, attach, deadline):
        self.execute = execute
        self.protocol = protocol
        self.attach = attach
        self.deadline = deadline
        self.error = None

    def dispatch(self, name, args, kwargs):
        if name not in ("read", "write", "run", "test", "look", "submit"):
            raise CallFailed("ValueError", f"Unknown workspace operation {name!r}")
        try:
            return getattr(self, "_" + name)(*args, **kwargs)
        except (ValueError, TypeError) as exc:
            raise CallFailed(type(exc).__name__, str(exc)) from exc

    def _command(self, command, timeout_s=30, *, limit=16000):
        if type(timeout_s) not in (int, float) or not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("timeout_s must be finite and positive")
        seconds = min(timeout_s, self.deadline - time.monotonic())
        if seconds < 0.01:
            raise Stop("The agent time budget expired.")
        # Cap simulator logs in the container. Preserve the inner exit status so
        # e.g. a syntax error is recoverable and a failed Docker exec is fatal.
        wrapped = (f"timeout -k 5s {seconds:.3f}s bash -c {shlex.quote(_text(command))} 2>&1 "
                   f"| tail -c {limit}; " "printf '\\n%s' \"${PIPESTATUS[0]}\"")
        if len(wrapped.encode()) > 120000:
            raise ValueError("Command too large. Write smaller chunks with append=True.")
        try:
            result = self.execute(wrapped, math.ceil(seconds) + 10)
            output, sep, code = (result.stdout or "").rpartition("\n")
            if result.return_code != 0 or not sep or not code.isdecimal():
                raise RuntimeError(f"Harbor exec failed (exit {result.return_code}): "
                                   f"{(result.stderr or result.stdout or '')[-500:]}")
        except Exception as exc:
            self.error = f"Agent container unavailable: {exc}"
            raise Stop(self.error) from exc
        return {"exit_code": int(code), "output": output}

    def _checked(self, command, **kwargs):
        result = self._command(command, **kwargs)
        if result["exit_code"]:
            raise CallFailed("RobotError", f"Exit {result['exit_code']}: {result['output']}")
        return result["output"]

    def _read(self, path, start=1, lines=180):
        if type(start) is not int or type(lines) is not int or min(start, lines) < 1:
            raise ValueError("start and lines must be positive integers")
        return self._checked(f"sed -n '{start},{start + lines - 1}p' -- {shlex.quote(_text(path))}")

    def _write(self, path, text, *, append=False):
        target = PurePosixPath("/workspace") / _text(path)
        if ".." in target.parts or not target.is_relative_to("/workspace") or not target.name:
            raise ValueError("Write files below /workspace")
        if type(append) is not bool:
            raise TypeError("append must be a boolean")
        redirect = ">>" if append else ">"
        self._checked(f"mkdir -p -- {shlex.quote(str(target.parent))} && "
                      f"printf %s {shlex.quote(_text(text))} {redirect} {shlex.quote(str(target))}")
        return f"Wrote {len(text.encode())} bytes to {target}"

    def _run(self, command, timeout_s=300):
        return self._command(command, timeout_s)

    def _test(self, seed=None, timeout_s=900):
        if seed is None:
            seed = self.protocol["seeds"][0]
        if type(seed) is not int or not 0 <= seed < 2**32:
            raise ValueError("Expected a uint32 seed")
        # Kit inspects the process command line during startup. Passing the
        # full probe with python -c can crash Isaac Sim 5.1 before it logs.
        # Use a short, real filename outside the delivered solution directory.
        command = ('probe=$(mktemp /tmp/hexashell.XXXXXXXX.py) || exit 1\n'
                   'trap \'rm -f -- "$probe"\' EXIT\n'
                   f'printf %s {shlex.quote(DEVELOPMENT)} > "$probe" && '
                   f'/opt/venv/bin/python -u "$probe" {seed}')
        return self._command(command, timeout_s)

    def _submit(self, note):
        if not _text(note).strip() or "\n" in note:
            raise ValueError("Provide a one-line note")
        return self._checked("submit -- " + shlex.quote(note), timeout_s=120).strip()

    def _look(self, path):
        # Transfer image bytes via exec, never a container-supplied host path.
        data = self._checked(f"head -c {MAX_IMAGE_BYTES + 1} -- {shlex.quote(_text(path))} | base64 -w0",
                             limit=2 * MAX_IMAGE_BYTES)
        raw = base64.b64decode(data, validate=True)
        if len(raw) > MAX_IMAGE_BYTES:
            raise ValueError("Save a smaller image (8 MiB maximum)")
        try:
            with Image.open(io.BytesIO(raw), formats=["PNG", "JPEG"]) as image:
                width, height = image.size
                if width * height > 16_000_000:
                    raise ValueError("Save an image with at most 16 million pixels")
                image.thumbnail((1600, 1600))
                self.attach("development", np.asarray(image.convert("RGB")), path)
        except (OSError, Image.DecompressionBombError) as exc:
            raise ValueError(f"Cannot open {path} as PNG or JPEG") from exc
        return width, height
