"""External Harbor agent. Only workspace commands enter the task container."""

from __future__ import annotations

import asyncio
import json
import re
import shlex

from harbor.agents.base import BaseAgent
from harbor.agents.options import AgentOptions

from ... import __version__
from ...runtime.episode import Episode, Settings
from . import protocol as P
from .session import EmbodiedSWESession

# The exported instructions include task.md and every rule. Check the binding
# and condition inside the agent world too, including direct Harbor invocations.
_METADATA = """
import json
from pathlib import Path
task = Path('/task')
print(json.dumps([json.loads((task / name).read_text()) for name in
                  ('protocol.json', 'condition.json')]))
"""


class Options(AgentOptions):
    settings: dict = {}


class HexaShellAgent(BaseAgent):
    options_model = Options

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        cfg = {"budget_s": P.EPISODE_S, "max_turns": P.REPLIES, **self.options.settings}
        if self.model_name:
            cfg["model"] = self.model_name
        self.settings = Settings(**cfg)

    @staticmethod
    def name():
        return "hexashell-embodiedswe"

    def version(self):
        return __version__

    async def setup(self, environment):
        if self.skills_dir:
            raise ValueError("EmbodiedSWE runs without Harbor skills")
        result = await environment.exec(
            'test "$(id -un)" = agent && test "$(id -u)" != 0 '
            '&& test ! -w /task/protocol.json && test ! -w /bench/robobench/__init__.py '
            '&& test -w /workspace/solution && test ! -e /tests/graders '
            '&& test ! -e /task/skills && test -z "${VLM_JUDGE_API_KEY:-}" '
            '&& command -v submit >/dev/null && /opt/venv/bin/python -c ' + shlex.quote(_METADATA),
            timeout_sec=30)
        if result.return_code:
            raise RuntimeError("Check the RoboBench agent user, read-only world, no-skill condition and submit CLI")
        self.protocol, condition = json.loads(result.stdout.strip().splitlines()[-1])
        P.check_condition(condition)
        P.check_protocol(self.protocol)

    async def run(self, instruction, environment, context):
        loop = asyncio.get_running_loop()
        pending = set()

        def execute(command, timeout):
            # Episode and its kernel are synchronous. All Harbor operations stay
            # on Harbor's loop, including cancellation during a simulator call.
            if session.cancelled.is_set():
                raise RuntimeError("Harbor cancelled the trial")
            future = asyncio.run_coroutine_threadsafe(
                environment.exec(command, cwd="/workspace", timeout_sec=timeout), loop)
            pending.add(future)
            try:
                if session.cancelled.is_set():
                    future.cancel()
                return future.result()
            finally:
                pending.discard(future)

        session = EmbodiedSWESession(self.protocol, instruction, execute)
        limit = re.search(r"^Agent wall-clock budget: ([0-9.e+\-]+) seconds\.$", instruction, re.M)
        if limit:
            self.settings.budget_s = min(self.settings.budget_s, float(limit[1]))
        episode = Episode(session, self.settings, self.logs_dir / "episodes")
        try:
            await asyncio.to_thread(episode.run)
        finally:
            session.cancelled.set()
            for future in tuple(pending):
                future.cancel()
            context.n_input_tokens = episode.tokens["prompt"]
            context.n_cache_tokens = episode.tokens["cached"]
            context.n_output_tokens = episode.tokens["completion"]
            context.metadata = {"task": session.task, "protocol": session.protocol, "skills": False,
                                "episode": episode.rec.dir.name, "end": episode.end, "turns": episode.turns}
        if episode.end in ("error", "gateway_error") or session.errors or episode.errors:
            raise RuntimeError(f"HexaShell failed: {session.errors + episode.errors}")
        if self.settings.script:
            log = episode.rec.dir / "cells.jsonl"
            if not log.exists() or any(json.loads(row)["error"] for row in log.read_text().splitlines()):
                raise RuntimeError(f"Scripted development failed. Inspect {log}")
