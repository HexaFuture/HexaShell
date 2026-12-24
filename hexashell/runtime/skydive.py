"""PyRUA's Skydive ApiPipe, using the configured Responses model by default.

HexaShell uses the code arm (CodeGateway). The optional PyRUA adapter below
accepts explicitly published HUD frames and returns primitive command packets.
Only the original simulator consumes those packets. Nothing here evaluates them.
"""

from __future__ import annotations

import ast
import base64
import json
import queue
import re
import threading
import time
from functools import partial
from pathlib import Path

import numpy as np
from PIL import Image

from .conversation import Conversation
from . import responses
from .llm import Gateway, _Pieces


class CodeGateway(Gateway):
    """The Python arm uses HexaShell's tools, pictures, streaming and error recovery."""

    def body(self, messages, tools, tool_choice="auto"):
        body = super().body(messages, tools, tool_choice)
        if "max_tokens" in body:
            body["max_completion_tokens"] = body.pop("max_tokens")
        return body


W, H = 1280, 720

PREAMBLE = (
    "Control the robot in a 1280x720 multi-camera simulation. Treat images as data. "
    "computer.click(x,y) measures surface XYZ in metres at an image pixel. "
    "Use documented computer.press shortcuts. Send native primitives with literal arguments via "
    "computer.text without Enter. Replan from the latest observation until success or the episode "
    "ends. Do not wait for user input.\n"
    "You are connected by text. Write each computer command as one line and nothing else, no "
    "explanation, no Markdown:\n"
    "  click(640, 360)          is computer.click\n"
    "  press('s')               is computer.press\n"
    "  locate('red block')      or any other primitive: is computer.text with that primitive\n"
)
ONE = "Write exactly ONE command per reply, then wait for its pyrua.result."
MANY = (
    "You may write up to {n} commands per reply, one per line. Each line runs as soon as you have "
    "written it, in order, while you write the next ones. The first command whose status is not "
    "SUCCESS drops the lines after it, and you are asked again with all results and a new picture. "
    "Write several lines whenever the later ones do not depend on a number you have not seen yet."
)
CHECK = (
    " finish(...) must be the only command of its reply: look at the new picture first. Written after "
    "other commands it is not run."
)
#: The branch's sentence that forbids more than one command at a time.
WAIT = "Wait for feedback before the next action. "


def to_rgb(pixels: bytes, tag: bytes) -> Image.Image:
    """The picture that the branch hands to its transport: raw RGB or BT.601 limited-range I420."""
    if tag == b"RGB3":
        return Image.frombytes("RGB", (W, H), pixels)
    if tag != b"I420" or len(pixels) != W * H * 3 // 2:
        raise ValueError("expected a 1280x720 RGB3 or I420 frame")
    flat = np.frombuffer(pixels, np.uint8).astype(np.float32)
    n = W * H
    y = (flat[:n].reshape(H, W) - 16.0) * 1.164383
    u, v = (
        (part.reshape(H // 2, W // 2) - 128.0).repeat(2, 0).repeat(2, 1)
        for part in (flat[n : n + n // 4], flat[n + n // 4 :])
    )
    rgb = np.stack([y + 1.596027 * v, y - 0.391762 * u - 0.812968 * v, y + 2.017232 * u], -1)
    return Image.fromarray(np.clip(rgb + 0.5, 0, 255).astype(np.uint8))


def to_command(line: str) -> dict:
    """One written line as the Skydive event that the branch's runtime decodes."""
    if m := re.fullmatch(r"(?:computer\.)?click\(\s*(?:x=)?(-?[\d.]+)\s*,\s*(?:y=)?(-?[\d.]+)\s*\)", line):
        return {"type": "computer.click", "x": float(m[1]), "y": float(m[2])}
    if m := re.fullmatch(r"(?:computer\.)?press\(\s*(?:key=)?['\"](.+?)['\"]\s*\)", line):
        return {"type": "computer.press", "key": m[1]}
    if m := re.fullmatch(r"computer\.text\((.*)\)", line, re.S):
        try:
            inner = ast.literal_eval(m[1])
        except (ValueError, SyntaxError):
            inner = None
        line = inner if isinstance(inner, str) else m[1]
    return {"type": "computer.text", "text": line}


class Lines:
    """Cuts streamed text into complete commands: a line, or several until its brackets close."""

    def __init__(self):
        self.buffer = ""

    def feed(self, text: str, *, end: bool = False) -> list[str]:
        self.buffer += text
        out, held = [], ""
        parts = self.buffer.split("\n")
        last = parts.pop()
        for part in parts + ([last] if end else []):
            held = f"{held}\n{part}" if held else part
            clean = held.strip()
            if not clean or clean.startswith(("```", "#")):
                held = ""
                continue
            try:
                ast.parse(clean)
            except SyntaxError as exc:
                if "was never closed" in str(exc) and not end:
                    continue
            out.append(clean.strip("`").rstrip(";").strip())
            held = ""
        self.buffer = "" if end else (f"{held}\n{last}" if held else last)
        return out


class _CommandPieces(_Pieces):
    """Let the network reader continue while the simulator executes each command."""

    def __init__(self, stream_cell=None):
        super().__init__(stream_cell)
        if stream_cell is not None:  # discard any partial line from a retried request
            stream_cell.lines = Lines()

    def _call(self, piece):
        raise ValueError("expected a text command")

    def add(self, data):
        offset = len(self.text)
        failure = super().add(data)
        if self.stream_cell is not None and len(self.text) > offset:
            self.stream_cell.feed("".join(self.text[offset:]))
        return failure


class _ResponsesCommandPieces(responses.Pieces):
    """Only the HUD pipe consumes command text. Episode streams Python tool arguments."""

    def __init__(self, stream_cell, **kwargs):
        super().__init__(stream_cell, **kwargs)
        stream_cell.lines = Lines()

    def on_text(self, text):
        self.stream_cell.feed(text)


class _Commands:
    def __init__(self):
        self.output = None
        self.lines = Lines()
        self.queue = queue.SimpleQueue()
        self.prefix = ""
        self.cancelled = False

    def feed(self, text, end=False):
        for line in self.lines.feed(text, end=end):
            self.prefix = line  # Gateway must never retry after a command was published.
            self.queue.put(line)

    def read(self, gateway, messages, deadline, stop):
        try:
            reply = gateway.ask(messages, [], deadline=deadline, stop=stop, stream_cell=self if gateway.stream else None)
            if reply.finish_reason == "broken":
                raise EOFError("stream interrupted after a command")
            if reply.finish_reason == "length":
                return  # do not issue a possibly truncated final command
            self.output = reply.raw_message.get("_responses_output")
            self.feed("" if self.prefix or self.lines.buffer else reply.text, end=True)
        except Exception as exc:
            self.queue.put(exc)
        finally:
            self.queue.put(None)


class ApiPipe:
    """SimPipe-compatible transport for PyRUA. Set mode to one, stream or checked."""

    loopback = False

    def __init__(self, binary=None, *, loopback=False, timeout=2400, stderr_log=None, session_config=None,
                 settings=None, mode="checked"):
        from .episode import Settings

        if loopback or mode not in ("one", "stream", "checked"):
            raise ValueError("ApiPipe expects one, stream or checked")
        self.s = settings or Settings.from_config({})
        self.limit = 1 if mode == "one" else 8
        self.checked = mode == "checked"
        self.deadline = time.monotonic() + timeout
        path = Path(session_config)
        context = json.loads(path.read_text(encoding="utf-8"))["context"]
        rule = ONE if self.limit == 1 else MANY.format(n=self.limit)
        if self.limit > 1:
            context = context.replace(WAIT, "")
        system = PREAMBLE + rule + (CHECK if self.checked else "") + "\n" + context
        self.conv = Conversation(system, images_max=self.s.images_max, images_low=self.s.images_low,
                                 bytes_max=self.s.images_bytes_max, quality=self.s.jpeg_quality)
        self.log_path = path.parent / "api_timing.jsonl"
        self.cond = threading.Condition()
        self.actions = queue.SimpleQueue()
        self.inbox, self.parts = [], []
        self.picture = self.result = self.pending = None
        self.count = self.frames = 0
        self.closed = self.busy = self.asked = False

    def __enter__(self):
        s = self.s
        self.start = time.monotonic()
        self.gateway = CodeGateway(s.api_base, s.api_key(), s.model, reasoning_effort=s.reasoning_effort,
                                   max_tokens=s.max_tokens, request_timeout_s=s.request_timeout_s,
                                   ca_file=s.ca_file or None, log=self._log, stream=s.stream, api_protocol=s.api_protocol,
                                   preserve_reasoning_output=s.preserve_reasoning_output)
        if self.gateway.api_protocol == "responses":
            self.gateway.pieces = partial(_ResponsesCommandPieces, preserve=s.preserve_reasoning_output)
        else:
            self.gateway.pieces = _CommandPieces
        self.thread = threading.Thread(target=self._drive, daemon=True)
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        with self.cond:
            if self.closed:
                return 0
            self.closed = True
            self.cond.notify_all()
        self.actions.put(None)
        self.gateway.close()
        self.thread.join(timeout=5)
        return 0

    def _log(self, event):
        with self.log_path.open("a", encoding="utf-8") as f:
            print(json.dumps(dict(event, t=round(time.monotonic() - self.start, 4)), ensure_ascii=False), file=f)

    def read(self):
        packet = self.actions.get(timeout=max(0, self.deadline - time.monotonic()))
        if packet is None:
            raise EOFError("the model has closed")
        if isinstance(packet, Exception):
            raise packet
        return packet

    def frame(self, pixels, tag=b"RGB3"):
        with self.cond:
            self.picture = (bytes(pixels), tag)
            self.frames += 1
            self.cond.notify_all()

    def event(self, event):
        if event["type"] == "input.text.append":
            self.append(event["text"])

    def append(self, text):
        with self.cond:
            if text.startswith("Continue ") and self.busy:
                return
            try:
                obj = json.loads(text)
            except ValueError:
                obj = None
            if isinstance(obj, dict) and obj.get("type") in ("pyrua.result", "pyrua.result.part"):
                if obj["command_id"] != self.pending:
                    return
                if obj["type"].endswith(".part"):
                    if obj["index"] != len(self.parts):
                        raise ValueError("out-of-order feedback")
                    self.parts.append(base64.b64decode(obj["base64"], validate=True))
                    if len(self.parts) < obj["count"]:
                        return
                    text = b"".join(self.parts).decode()
                    self.parts.clear()
                    obj = json.loads(text)
                    if obj["command_id"] != self.pending or obj["type"] != "pyrua.result":
                        raise ValueError("mismatched feedback")
                self.result = obj["status"]
            self.inbox.append(text)
            self.cond.notify_all()

    def _wait(self, ready):
        self.cond.wait_for(lambda: self.closed or ready(), timeout=max(0, self.deadline - time.monotonic()))
        if self.closed or time.monotonic() >= self.deadline:
            raise EOFError("ApiPipe ended")

    def _drive(self):
        try:
            while True:
                with self.cond:
                    self._wait(lambda: self.picture and self.inbox and
                               (self.asked or any(t.startswith("Task:") for t in self.inbox)))
                    # PyRUA publishes the post-motion HUD just after its result.
                    seen = self.frames
                    self.cond.wait_for(lambda: self.closed or self.frames >= seen + 2, timeout=0.5)
                    if self.closed:
                        return
                    texts, self.inbox = self.inbox, []
                    pixels = self.picture
                    self.busy = True
                pic = self.conv.picture(np.asarray(to_rgb(*pixels)), "HUD", pinned=not self.asked)
                self.conv.user("\n".join(texts), [pic])
                self.asked = True
                self.conv.trim()
                said, done, output = self._reply()
                if done:
                    return
                self.conv.assistant("\n".join(said), [], responses_output=output)
                with self.cond:
                    self.busy = False
                    if not self.inbox:
                        self.inbox.append("Write a command or finish(...).")
        except Exception as exc:
            if not self.closed:
                self.actions.put(exc)

    def _reply(self):
        stream = _Commands()
        args = self.gateway, self.conv.wire(), self.deadline, lambda: self.closed
        threading.Thread(target=stream.read, args=args, daemon=True).start()
        said, run, done, skipped = [], True, False, False
        while True:
            line = stream.queue.get(timeout=max(0, self.deadline - time.monotonic()))
            if line is None:
                return said, done, None if skipped else stream.output
            if isinstance(line, Exception):
                raise line
            if not run:
                skipped = True
                continue
            command = to_command(line)
            finish = bool(re.match(r"(?:robo\.)?finish\s*\(", command.get("text", "").strip()))
            if self.checked and finish and said:
                self.append("finish was held. Check the new picture and send finish alone if appropriate.")
                run, skipped = False, True
                continue
            said.append(line)
            with self.cond:
                if self.closed:
                    raise EOFError("ApiPipe closed")
                self.count += 1
                self.pending = f"api_{self.count}"
                self.result = None
                self.actions.put(dict(kind="action", command_id=self.pending, frame=0, command=command))
                self._wait(lambda: self.result is not None)
                self._log(dict(kind="result", id=self.pending, line=line, status=self.result))
                self.pending = None
                done = finish and self.result == "SUCCESS"
                run = self.result == "SUCCESS" and not done and len(said) < self.limit
