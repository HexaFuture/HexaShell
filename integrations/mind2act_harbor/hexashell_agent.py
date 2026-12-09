"""Harbor 0.28 external agent: run the HexaShell HTTP adapter inside its client container.

    PYTHONPATH=integrations/mind2act_harbor harbor run -a hexashell_agent:HexaShellAgent ...

Provide OPENAI_API_KEY through the host environment or Harbor's agent env overlay.
No simulator files, private layouts or scoring code are copied into the client.
"""

import json
import shlex

from harbor.agents.base import BaseAgent


class HexaShellAgent(BaseAgent):
    def __init__(self, *args, settings=None, smoke=False, **kwargs):
        super().__init__(*args, **kwargs)
        self.settings = dict(settings or {})
        self.smoke = smoke

    @staticmethod
    def name():
        return "hexashell-mind2act"

    def version(self):
        return "0.1.0"

    async def setup(self, environment):
        result = await environment.exec("python3 -c 'import hexashell.benches.mind2act.harbor'", timeout_sec=60)
        if result.return_code:
            raise RuntimeError("HexaShell is missing from the client image: " + (result.stderr or ""))

    async def run(self, instruction, environment, context):
        self.logs_dir.mkdir(parents=True, exist_ok=True)
        instruction_path = self.logs_dir / "harbor-instruction.md"
        instruction_path.write_text(instruction)
        await environment.upload_file(instruction_path, "/tmp/hexashell-instruction.md")
        env = dict(self.extra_env)
        key = self._get_env("OPENAI_API_KEY")
        if not self.smoke and not key:
            raise ValueError("OPENAI_API_KEY is required for a model episode")
        if key:
            env["OPENAI_API_KEY"] = key
        settings = {"api_key_file": "", **self.settings}
        if self.model_name:
            settings["model"] = self.model_name
        if self.smoke:
            settings["script"] = "/opt/hexashell/integrations/mind2act_harbor/smoke.py"
        command = ["python3", "-m", "hexashell.benches.mind2act.harbor", "--out", "/logs/agent/episodes",
                   "--instruction", "/tmp/hexashell-instruction.md"]
        for name, value in settings.items():
            command += ["--set", f"{name}={str(value).lower() if isinstance(value, bool) else value}"]
        result = await environment.exec(shlex.join(command) + " > /logs/agent/hexashell.log 2>&1", env=env)
        summary_path = self.logs_dir / "hexashell-summary.json"
        await environment.download_file("/logs/agent/episodes/summary.json", summary_path)
        summary = json.loads(summary_path.read_text())
        tokens = summary.get("tokens") or {}
        context.n_input_tokens = tokens.get("prompt", 0)
        context.n_cache_tokens = tokens.get("cached", 0)
        context.n_output_tokens = tokens.get("completion", 0)
        context.metadata = summary
        if result.return_code:
            raise RuntimeError(f"HexaShell failed: {summary.get('errors')}; see agent/hexashell.log")
