"""The episode process of a Mind2Act attempt: HexaShell's end of the adapter's link.

    python -m hexashell.benches.mind2act.link --socket PATH --out DIR [--config FILE] [--set NAME=VALUE ...]

The launcher (:mod:`.launch`) starts it with HexaShell's Python before each attempt of the official runner.
It listens on the unix socket ``PATH`` and takes the adapter's connection when the runner resets the scene
(the runner's worker first starts Kit and builds the scene: a minute or more).  The adapter's first message
(``open``) has the case, the public task, the clock and limits, the station it measured, the official goal
text and the first observation.  Then one :class:`~hexashell.runtime.episode.Episode` of
:class:`.session.Mind2ActSession` runs: each row a motion sends answers the adapter's latest observation
(``row``) and the observation after it comes back (``obs``).

The end: when the runner ends the episode (the task complete, its physics budget spent, a failure) the
adapter's ``close`` arrives in place of an observation.  When our side ends first (finish, replies or time
used up, an error), the episode's last answer is ``finish``: the adapter holds the robot as it was last sent
for a while (:data:`.protocol.HOLD_S` of simulated time, or until the runner ends), then stops the episode, and
its ``close`` arrives.  The process waits for that ``close`` (or the end of the connection), writes the record
under ``--out`` (``<attempt>_<time>``) and prints one JSON line: the record's folder and the episode's end.

Settings: the coding-agent budget as defaults (:data:`.protocol.REPLIES` replies, :data:`.protocol.EPISODE_S`
seconds), then ``--config`` (``config/benches.yml``), ``HEXASHELL_<NAME>`` variables and ``--set``.
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import sys
import time
from dataclasses import fields
from pathlib import Path
from typing import Any, Callable

from .. import wire
from . import protocol as P

ROOT = Path(__file__).resolve().parents[3]
#: how long to wait for the adapter's connection (s): Kit's start and the scene's build come first
ACCEPT_S = 1800.0
#: after finish, how long the adapter may hold the robot before its close (s): protocol.HOLD_S of simulated
#: time (3,600 ticks, some 90 s of wall clock on a busy GPU), with room for a slow scene
CLOSE_S = 1200.0


class RowLink:
    """The adapter's connection, seen from the episode: rows out, observations back."""

    def __init__(self, sock: socket.socket, opening: dict, replies: Callable[[], int] = lambda: 0):
        if opening.get("op") != "open":
            raise ValueError(f"the adapter's first message is {opening.get('op')!r}, not open")
        self.sock = sock
        self.opening = opening
        #: the model's replies so far (each row tells the adapter, which counts them as the runner's decisions)
        self.replies = replies
        self.physics_ticks = int(opening["limits"]["physics_ticks"])
        self.last_tick = int(opening["first"]["tick"])
        self.rows = 0
        self.rendered = 0
        #: the runner ended the episode (the adapter's close came), or the connection ended
        self.closed = False
        self.close_info: dict | None = None
        #: our side ended the episode (finish sent): the adapter holds the robot
        self.finished = False
        self.finish_reason: str | None = None
        self.seconds = 0.0

    # -- rows ----------------------------------------------------------------------------------------
    def play(self, row: dict, *, more: bool, render: bool) -> dict | None:
        """Answer the adapter's latest observation with ``row``; the observation after it (None: the
        runner ended the episode)."""
        if self.closed or self.finished:
            return None
        t0 = time.monotonic()
        try:
            wire.send(self.sock, {"op": "row", **row, "more": bool(more), "render_next": bool(render),
                                  "replies": int(self.replies())})
        except (wire.WireError, OSError) as exc:
            self._closed({"op": "close", "error": f"send: {exc}"})
            return None
        self.rows += 1
        msg = self._recv()
        self.seconds += time.monotonic() - t0
        if msg is None:
            if self.close_info is not None and "error" not in self.close_info:
                # the runner played the row, then ended (a result check at the chunk's end, or the budget)
                self.last_tick += P.TICKS_PER_ROW
            return None
        obs = msg["obs"]
        self.last_tick = int(obs["tick"])
        if obs.get("rgb"):
            self.rendered += 1
        return obs

    def _recv(self) -> dict | None:
        try:
            msg = wire.recv(self.sock)
        except (wire.WireError, OSError) as exc:
            self._closed({"op": "close", "error": f"recv: {exc}"})
            return None
        op = msg.get("op")
        if op == "obs":
            return msg
        if op == "close":
            self._closed(msg)
            return None
        self._closed({"op": "close", "error": f"unexpected message {op!r}"})
        return None

    def _closed(self, info: dict) -> None:
        self.closed = True
        self.close_info = {k: v for k, v in info.items() if k != "op"}

    def finish(self, reason: str) -> None:
        """Our side is done: the adapter holds the robot as it was last sent, then stops the episode."""
        if self.closed or self.finished:
            return
        self.finished = True
        self.finish_reason = reason
        try:
            wire.send(self.sock, {"op": "finish", "reason": reason, "replies": int(self.replies())})
        except (wire.WireError, OSError) as exc:
            self._closed({"op": "close", "error": f"finish: {exc}"})

    def wait_close(self, timeout_s: float = CLOSE_S) -> None:
        """After finish: the adapter's close, when the runner has ended the episode."""
        if self.closed:
            return
        self.sock.settimeout(timeout_s)
        try:
            while not self.closed:
                msg = self._recv()
                if msg is not None:  # an observation after finish: not expected, the adapter holds by itself
                    continue
        except socket.timeout:
            self._closed({"op": "close", "error": f"no close within {timeout_s:.0f} s"})
        finally:
            try:
                self.sock.close()
            except OSError:
                pass

    # -- the end -------------------------------------------------------------------------------------
    def ended_early(self) -> bool:
        """The runner ended the episode before its physics budget was spent (the task complete, or a failure)."""
        return self.closed and self.last_tick < self.physics_ticks

    def over_reason(self) -> str:
        step, limit = self.last_tick // P.TICKS_PER_ROW, self.physics_ticks // P.TICKS_PER_ROW
        if self.finished:
            return f"you finished; the robot holds still for {P.HOLD_S:.0f} s of simulated time, then the scene is judged"
        if not self.closed:
            return "the episode is over"
        if self.ended_early():
            return (f"the benchmark ended it after step {step} of {limit}, before the simulated time ran out "
                    "(it ends this way when the task is complete, or can no longer be completed; the score is not "
                    "shown)")
        return f"the simulated time is used up ({limit} steps)"

    def verdict(self) -> dict:
        return {"success": None, "judged_by": "the official runner (see the launcher's summary)",
                "step": self.last_tick // P.TICKS_PER_ROW, "step_limit": self.physics_ticks // P.TICKS_PER_ROW,
                "ended_by": ("ours" if self.finished else "runner_early" if self.ended_early()
                             else "runner_budget" if self.closed else None)}

    def report(self) -> dict:
        return {"rows": self.rows, "rendered": self.rendered, "last_tick": self.last_tick,
                "physics_ticks": self.physics_ticks, "finished": self.finished, "finish_reason": self.finish_reason,
                "closed": self.closed, "close": self.close_info, "link_s": round(self.seconds, 1)}


# -- the process ------------------------------------------------------------------------------------------
def settings_for(config: str | None, sets: list[str]):
    from ...runtime.episode import Settings
    from ..run import load_config

    cfg = {"max_turns": P.REPLIES, "budget_s": P.EPISODE_S, "ladder": False, **load_config(config)}
    settings = Settings.from_config(cfg)
    names = {f.name for f in fields(Settings)}
    for item in sets:
        name, sep, value = item.partition("=")
        if not sep or name not in names:
            raise SystemExit(f"--set {item!r}: NAME=VALUE with NAME one of {', '.join(sorted(names))}")
        kind = type(getattr(settings, name))
        if kind is bool:
            setattr(settings, name, value.strip().lower() in ("1", "true", "yes", "on"))
        else:
            setattr(settings, name, kind(value))
    if settings.max_turns > P.REPLIES:
        raise SystemExit(f"max_turns {settings.max_turns}: the coding-agent budget allows {P.REPLIES} decisions")
    if settings.budget_s > P.EPISODE_S:
        raise SystemExit(f"budget_s {settings.budget_s:g}: at most {P.EPISODE_S:g} within the official wall clock")
    return settings


def listen(path: str) -> socket.socket:
    if os.path.exists(path):
        os.unlink(path)
    server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    server.bind(path)
    os.chmod(path, 0o600)
    server.listen(1)
    return server


def accept(server: socket.socket, timeout_s: float) -> tuple[socket.socket, dict]:
    server.settimeout(timeout_s)
    conn, _ = server.accept()
    conn.settimeout(None)
    return conn, wire.recv(conn)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m hexashell.benches.mind2act.link", description=__doc__.splitlines()[0])
    ap.add_argument("--socket", required=True, help="the unix socket the adapter connects to")
    ap.add_argument("--out", required=True, help="the folder the episode's record goes under")
    ap.add_argument("--config", default=str(ROOT / "config" / "benches.yml"))
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE")
    ap.add_argument("--accept-s", type=float, default=ACCEPT_S)
    args = ap.parse_args(argv)
    settings = settings_for(args.config, args.set)

    server = listen(args.socket)
    summary: dict[str, Any] = {"socket": args.socket}
    try:
        try:
            conn, opening = accept(server, args.accept_s)
        except socket.timeout:
            summary["error"] = f"no adapter within {args.accept_s:.0f} s"
            print(json.dumps(summary), flush=True)
            return 2
        finally:
            server.close()
            try:
                os.unlink(args.socket)
            except OSError:
                pass
        from ...runtime.episode import Episode
        from .session import Mind2ActSession

        link = RowLink(conn, opening)
        case = opening.get("case") or {}
        session = Mind2ActSession({"task_name": (opening.get("public") or {}).get("task"),
                                   "eval_seed": case.get("case_id"), "layout": case.get("difficulty")}, link)
        episode = Episode(session, settings, Path(args.out))
        link.replies = lambda: episode.turns
        episode.run()
        summary.update({"record": str(episode.rec.dir), "case": case.get("case_id"), "end": episode.end,
                        "turns": episode.turns, **link.report()})
        result = episode.rec.dir / "result.json"
        if result.exists():
            summary["errors"] = json.loads(result.read_text()).get("errors")
    finally:
        print(json.dumps(summary, ensure_ascii=False, default=str), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
