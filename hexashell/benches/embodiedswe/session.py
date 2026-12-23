"""One coding session. The environment and the verifier belong to Harbor."""

from __future__ import annotations

import copy
import json
import threading
import time

from ...runtime.session import Session
from .host import Workspace
from .protocol import check_protocol


class EmbodiedSWESession(Session):
    bench = "embodiedswe"
    proxy = "hexashell.benches.embodiedswe.proxy"
    deadline_budgets = 1

    def __init__(self, protocol, instruction, execute):
        self.task = check_protocol(protocol)
        seeds = protocol["seeds"]
        super().__init__({"task_name": self.task, "eval_seed": seeds[0] if len(seeds) == 1 else None})
        self.protocol = protocol
        self.instruction_text = instruction
        self.execute = execute
        self.cancelled = threading.Event()
        self.host = None

    def record_name(self):
        seed = self.info["eval_seed"]
        return f"{self.task}_s{seed}" if seed is not None else f"{self.task}_multiseed"

    def open(self, settings, rec, attach):
        settings.skills = settings.ladder = False
        self.host = Workspace(self.execute, self.protocol, attach, time.monotonic() + settings.budget_s)
        rec.write_json("protocol.json", self.protocol)

    @property
    def instruction(self):
        return self.instruction_text

    def card(self, settings):
        text = self.instruction + "\n\n## Exported protocol\n\n" + json.dumps(self.protocol, indent=2) + "\n"
        return text, {"task": self.task, "preset": self.protocol["preset"], "skill": False}

    def start_pictures(self):
        return []

    def dispatch(self, name, args, kwargs):
        return self.host.dispatch(name, args, kwargs)

    @property
    def over(self):
        return self.cancelled.is_set() or bool(self.host and self.host.error)

    def over_text(self):
        return self.host.error or "Harbor stopped the coding session."

    @property
    def step(self):
        return None

    @property
    def verdict(self):
        return None

    def conclude(self, timeout_s):
        if self.host and self.host.error:
            self.errors.append(self.host.error)
        return None

    def report(self, finish):
        # Episode normally maps a missing verdict to False. Here even a successful
        # delivery has no score until the separate verifier finishes.
        return {"success": None, "score": None, "judged_by": "Harbor separate verifier",
                "protocol": self.protocol}

    def tools(self):
        from ...runtime.episode import TOOLS

        python, finish = copy.deepcopy(TOOLS)
        finish["function"]["description"] = "End development and leave solution/ for separate verification."
        finish["function"]["parameters"]["properties"]["status"] = {
            "type": "string", "enum": ["delivered", "keep_partial", "stuck"]}
        return [python, finish]

    def timing_note(self):
        return "development commands count against the wall clock. Submit progress before the deadline."

    def cell_note(self):
        left = max(0, int(self.host.deadline - time.monotonic()))
        return f"Up to {left} seconds of development time left."

    def nudge_text(self):
        return "Use python to develop and test your solution or finish to leave it for grading."

    def finished_text(self):
        return "Development ended. Harbor will evaluate the submissions and final solution."
