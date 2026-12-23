"""Run the official Harbor job from benches.run, in a dedicated Python 3.12 environment."""

from __future__ import annotations

import asyncio
import json
import os
import subprocess
import sys
import uuid
from dataclasses import asdict
from pathlib import Path

from . import protocol as P

ROOT = Path(__file__).resolve().parents[3]


def launch(args, python, env_file, egl):
    from ..run import settings_for
    from ..session import read_env_file

    settings = settings_for("embodiedswe", args.task, args.config, args.set)
    env = {**os.environ, **read_env_file(env_file)}
    dataset = args.dataset or env.get("HEXASHELL_EMBODIEDSWE_DATASET")
    if not dataset and not args.check:
        raise SystemExit("Supply --dataset or HEXASHELL_EMBODIEDSWE_DATASET (an official Harbor export)")
    if egl is not None:
        env["ROBOBENCH_GPU"] = str(egl)
    env["PYTHONPATH"] = str(ROOT)
    env.setdefault("LITELLM_LOCAL_MODEL_COST_MAP", "True")
    task = "all" if args.task == "all" else P.task_id(args.task)
    request = dict(task=task, seed=args.seed, dataset=dataset, check=args.check,
                   out=args.out, settings=asdict(settings))
    # Keep Harbor and its dependency pins out of the existing policy environment.
    return subprocess.run([python, "-m", __name__], input=json.dumps(request), text=True, env=env).returncode


def selected(dataset, task, seed):
    """Validate the complete export before selecting trials. Never rewrite a preset or seed."""
    from harbor_support.validate import validate_dataset

    validate_dataset(dataset)
    manifest = json.loads((dataset / "dataset.json").read_text())
    P.check_condition(manifest["condition"])
    names = [entry["task"] for entry in manifest["tasks"]]
    if task != "all" and task not in names:
        raise ValueError(f"{task} missing from {dataset}")
    trials = names if task == "all" else [task]
    for name in trials:
        folder = dataset / name / "environment/task"
        P.check_condition(json.loads((folder / "condition.json").read_text()))
        if (folder / "skills").exists():
            raise ValueError(f"Unexpected skills in the exported task {name}")
        protocol = json.loads((folder / "protocol.json").read_text())
        if protocol != json.loads((dataset / name / "tests/protocol.json").read_text()):
            raise ValueError(f"Agent and verifier protocols differ for {name}")
        if P.check_protocol(protocol) != name:
            raise ValueError(f"Preset mismatch for {name}")
        if seed is not None and protocol["seeds"] != [seed]:
            raise ValueError(f"{name} has exported seeds {protocol['seeds']}. Omit --seed or re-export.")
    return trials, len(names)


def prepare_job_dir(path):
    """A private parent for Harbor's Docker bind mounts, including on shared storage."""
    path.mkdir(mode=0o700, parents=True, exist_ok=False)
    # A shared filesystem's inherited default ACL can force mode 0750 on
    # root-created verifier/rollouts/<id>. The non-root grade worker then
    # cannot traverse its own inputs. Only change this new, private directory.
    acl = "system.posix_acl_default"
    if acl in os.listxattr(path):
        os.removexattr(path, acl)


async def run(task, seed, dataset, check, out, settings):
    from importlib.metadata import PackageNotFoundError, version

    try:
        if version("harbor") != "0.24.0":
            raise ValueError("Use harbor==0.24.0 for EmbodiedSWE")
    except PackageNotFoundError:
        raise ValueError("Run scripts/setup/setup_embodiedswe.sh and set HEXASHELL_EMBODIEDSWE_PYTHON") from None

    from harbor.job import Job
    from harbor.models.job.config import JobConfig, RetryConfig
    from harbor.models.trial.config import AgentConfig, EnvironmentConfig, TaskConfig

    from .agent import HexaShellAgent

    upstream = Path(os.environ.get("HEXASHELL_EMBODIEDSWE_ROOT", ROOT.parent / "EmbodiedSWE")).resolve()
    if not (upstream / "eval/harbor_support").is_dir():
        raise ValueError("Set HEXASHELL_EMBODIEDSWE_ROOT to the EmbodiedSWE checkout with Harbor support")
    sys.path.insert(0, str(upstream / "eval"))
    from harbor_support.catalog import TASKS
    from harbor_support.report import summarize

    if {spec.id: spec.preset for spec in TASKS} != P.PRESETS:
        raise ValueError("The upstream Harbor roster has changed. Check the pinned EmbodiedSWE revision.")
    if not dataset:
        if seed is not None:
            raise ValueError("An export is required to check --seed")
        print(json.dumps({"catalog": P.PRESETS, "dataset": None, "agent": HexaShellAgent.import_path()}))
        return
    dataset = Path(dataset).resolve()
    names, count = selected(dataset, task, seed)
    config = JobConfig(
        job_name="embodiedswe-" + uuid.uuid4().hex[:12], jobs_dir=Path(out).absolute(),
        n_concurrent_trials=1, retry=RetryConfig(max_retries=0),
        environment=EnvironmentConfig(type="docker", delete=True),
        agents=[AgentConfig(import_path=HexaShellAgent.import_path(), model_name=settings["model"],
                            kwargs={"settings": settings})],
        tasks=[TaskConfig(path=dataset / name) for name in names],
    )
    if check:
        print(json.dumps({"dataset": str(dataset), "tasks": names, "skills": False, "trials": len(names)}))
        return
    prepare_job_dir(config.jobs_dir / config.job_name)
    job = await Job.create(config)
    print(f"Harbor job {job.job_dir}", flush=True)
    await job.run()
    if len(names) == count:
        summary = summarize(dataset, [job.job_dir])
        (job.job_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        print(json.dumps({"job": str(job.job_dir), "tasks": count, "mean": summary["mean"]}))
    else:
        # A single task from a larger export is a partial job. The official
        # summarizer checks all partitions together once the roster is complete.
        from harbor.models.trial.result import TrialResult

        path, = job.job_dir.glob("*/result.json")
        trial = TrialResult.model_validate_json(path.read_text())
        if trial.exception_info and trial.exception_info.exception_type != "AgentTimeoutError":
            raise RuntimeError(f"{trial.exception_info.exception_type} in {path}")
        if trial.verifier_result is None or not trial.verifier_result.rewards:
            raise RuntimeError(f"No verifier reward in {path}")
        print(json.dumps({"job": str(job.job_dir), "task": task, "rewards": trial.verifier_result.rewards}))


if __name__ == "__main__":
    try:
        asyncio.run(run(**json.load(sys.stdin)))
    except (ValueError, KeyError, OSError) as exc:
        sys.exit(f"EmbodiedSWE: {exc}")
