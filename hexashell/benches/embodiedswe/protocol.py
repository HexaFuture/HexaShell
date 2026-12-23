"""EmbodiedSWE-Bench, Harbor 0.24.0, upstream 67f44e8 (2026-12-22).

One episode develops a solution directory. The official verifier runs the
distinct submissions and final delivery on the exported seeds in fresh processes.
There is no online verdict or policy step limit. The export owns the seeds, batch
size, controller, timeouts and checkpoint limit. We use the Harbor condition
without staged_planning, no task notes and HexaShell's own reply limit.
"""

from __future__ import annotations

import math

REPLIES = 100
EPISODE_S = 14400
SELECTION = "best_mean_score_then_success_then_earliest"

# Public bindings from eval/harbor_support/catalog.py. Each short ID has exactly
# one binding, including the four Newton tasks and the mobile G1 presets.
PRESETS = {name: f"{name}.{binding}" for binding, names in {
    "franka.osc": (
        "assembly.allen_bolt", "assembly.bulb", "assembly.nut_thread", "assembly.pc_gpu",
        "assembly.pc_gpu_ram", "assembly.pc_motherboard", "assembly.pc_ram",
        "packing.pen_holder", "packing.tool_packing", "puzzle.coffee", "puzzle.spatula",
        "cutting.slice", "cutting.dice"),
    "bimanual_franka.osc": ("assembly.ikea_table", "assembly.so101", "puzzle.syringe"),
    "g1.pink_ik": ("packing.egg_carton", "packing.clear_organic_objects", "puzzle.push_shapes",
                   "puzzle.classify_objects", "puzzle.stack_blocks"),
    "franka.joint": ("deformable.tshirt", "deformable.dumpling"),
    "bimanual_franka.joint": ("deformable.latte",),
    "aloha.joint": ("deformable.knot",),
    "g1.loco_pink_ik": ("locomanip.fruit_delivery", "locomanip.box_to_bin", "locomanip.wheel_carry"),
}.items() for name in names}


def task_id(task: str) -> str:
    """Accept the Harbor ID or its exact, fully qualified RoboBench preset."""
    name = ".".join(task.split(".")[:2])
    if name not in PRESETS or task not in (name, PRESETS[name]):
        raise ValueError(f"Unknown EmbodiedSWE task {task!r}. Use a Harbor ID such as assembly.bulb.")
    return name


def check_condition(condition: dict) -> None:
    if (condition.get("skills") != [] or condition.get("tools") != []
            or condition.get("features", {}).get("control_mode") is not False):
        raise ValueError("Build and export with integrations/embodiedswe_harbor/condition.yaml "
                         "(no skills or tools, frozen controller)")


def check_protocol(data: dict) -> str:
    """Return the short task ID. Reject drift before spending a model call."""
    preset = data["preset"]
    task = task_id(preset)
    if (data.get("schema_version") != 1 or data.get("selection") != SELECTION
            or preset != PRESETS[task] or data.get("scene") != task.split(".")[1]
            or data.get("worker_user") != "agent"):
        raise ValueError(f"Unexpected EmbodiedSWE protocol for {preset}")
    seeds = data["seeds"]
    if (not isinstance(seeds, list) or not seeds
            or any(type(s) is not int or not 0 <= s < 2**32 for s in seeds)
            or len(set(seeds)) != len(seeds)):
        raise ValueError("Expected a nonempty list of distinct uint32 seeds")
    for key in ("num_envs", "max_submissions"):
        if type(data[key]) is not int or data[key] < 1:
            raise ValueError(f"Invalid {key}")
    for key in ("rollout_timeout_sec", "termination_grace_sec"):
        if type(data[key]) not in (int, float) or not math.isfinite(data[key]) or data[key] <= 0:
            raise ValueError(f"Invalid {key}")
    newton = task.startswith("deformable.")
    if data.get("cameras") is not newton or (newton and data["num_envs"] != 1):
        raise ValueError(f"Unexpected camera or batch configuration for {task}")
    return task
