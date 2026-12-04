"""The Mind2Act World protocol: tasks, cases, clock and budget of an episode.

Mind2Act World (the public release, MIT: github.com/Mind2Act/Mind2Act_World, main 9159b6f = tag v1.0.2 plus
two commits; development assets ``release-v1.0.1``, see :data:`ASSETS`) has 30 tasks in three suites of ten
(Mind, Act, Mind2Act), each at three difficulties: 90 cells.  The public development layouts are Clean
scenes with 20 train and 10 validation layouts per cell (2700 in all).  The organizers evaluate on held-out
layouts that are not public; nothing here runs them.

Our parts (``cases.json``, written by :mod:`.cases`):

- learn: four train layouts of every cell (360), the four with the smallest
  ``sha256("mind2act-split-v2:" + case_id)``;
- validation: two validation layouts of every cell (180), chosen the same way.

The other 16 train and 8 validation layouts of a cell stay unused (the pool for a cell that needs more
learning layouts later).

An episode runs on the official runner (``run_attempt``, one fresh Isaac worker per case) with the official
agent budget of the case's task and difficulty (``coding-agent-e2e-x4-v1``): four times the cell's end-to-end
physics ticks (from the release's ``policy_budget_cells.json``, filled in by the official job builder), 150
decisions, 21600 s wall clock from the worker's start.  One reply of our model is one decision.  The runner
calls the adapter (:mod:`.adapter`) on every control row; physics stands still until the adapter answers, so
the model's thinking costs no simulated time.

Differences from the official evaluation:

- Our own interface (HexaShell's ``python`` tool and robot calls) instead of the official tool agent with its
  four tools; the result is reported as "HexaShell's interface on the agent budget", apart from the official
  agent's entries.
- The launcher is ours (:mod:`.launch`): a GPU is admitted by its free memory (the machine's GPUs are
  shared with other evaluations).  Everything inside ``run_attempt`` (worker, wall clock, sealing, scoring)
  is the official code.
- A layout whose spec has no ``cameras`` (the official runner then observes only the head camera for any
  adapter but its XPolicyLab one) is run from a copy of its spec with the three cameras the release authors
  in its other specs (:func:`.launch.with_cameras`); nothing else of the spec changes.
- The model is given the camera models and the two arm bases and the table height of the case (measured from
  the case's station, as the official deployment measures the mounts and table height it gives its agent),
  and the official TASK RECIPE of the cell.

Pure Python: both the episode side and the adapter (in the Isaac interpreter) import it.
"""

from __future__ import annotations

import hashlib
import json
from functools import lru_cache
from pathlib import Path

CASE_LIST = Path(__file__).resolve().parent / "cases.json"

#: suite -> its ten tasks, in the release's order
SUITES = {
    "Mind": ("E1", "E2", "F1", "F2", "M1", "M2", "P1", "P2", "S1", "S2"),
    "Act": ("DR1", "DR2", "DR3", "DR4", "PR1", "PR2", "PR3", "PR4", "PR5", "PR6"),
    "Mind2Act": ("CP01", "CP02", "CP03", "CP04", "CP05", "CP06", "CP07", "CP08", "CP09", "CP10"),
}
TASKS = tuple(task for tasks in SUITES.values() for task in tasks)
DIFFICULTIES = ("easy", "medium", "hard")
#: the task's title in the release's README (task ids as in the code)
TITLES = {
    "E1": "Duplicate Item Identification", "E2": "Object-Code Keypad Entry",
    "F1": "Unknown Button Mapping and Slider Navigation", "F2": "Color-Block Trial Ordering",
    "M1": "Workpiece Tracking and Route Reproduction", "M2": "Memory Card Matching",
    "P1": "Order-Based Meal Assembly", "P2": "Steamer Stack Order Reconstruction",
    "S1": "Rotating Tray Layout Reconstruction", "S2": "Hidden-Zone Navigation",
    "DR1": "Continuous Conveyor Picking", "DR2": "Light-Guided Button Response",
    "DR3": "Periodic Gate Crossing and Withdrawal", "DR4": "Ball-on-Tray Transport and Placement",
    "PR1": "Linear Resistor Adjustment", "PR2": "Rotary Voltage Regulator Setting", "PR3": "Marker Line Tracing",
    "PR4": "Cloth Edge Alignment and Placement", "PR5": "Oriented Stamp Placement",
    "PR6": "Domino Chain Bell Ringing",
    "CP01": "Conveyor Meal Assembly", "CP02": "Rotating Cake Decoration", "CP03": "Dynamic Rack Loading",
    "CP04": "Dual-Arm Cooking", "CP05": "Keyboard Sequence Reproduction",
    "CP06": "Produce Weighing and Balancing", "CP07": "Bridge Construction",
    "CP08": "Reference-Guided Block Construction", "CP09": "Whiteboard Drawing Reconstruction",
    "CP10": "Predictive Ball Return and Red-Ball Avoidance",
}
#: tasks the runner checks on every physics tick (the others at the end of each chunk of rows)
EVENT_TASKS = frozenset(("E1", "E2", "F2", "M1", "DR2", "CP04", "CP05", "CP10"))
#: the development assets (public, huggingface.co/datasets/Mind2Act-World/mind2act-dev-assets): the release
#: folder the archives come from, its revision and the digest of its ``INSTANCE-MAP.json`` (:mod:`.cases`)
ASSETS = {"release": "release-v1.0.1", "revision": "8690686b0b5de5979c3fb516d5888f0df6df4b31",
          "instance_map_sha256": "e25efa166d9810ae91f3f355a7031b56af6da82bcb461808cc1e45f02c5c26dd"}
#: the evaluator this was made for (github.com/Mind2Act/Mind2Act_World)
CODE_COMMIT = "9159b6f029c925e0e1d53ab510e77a3efb7b249e"

#: the parts of a cell's cases in ``cases.json``, where they come from and how many each has
PARTS = ("learn", "validation")
PART_CASES = {"learn": 4, "validation": 2}
PART_SPLITS = {"learn": "train", "validation": "validation"}
SPLIT_SALT = "mind2act-split-v2:"

#: physics ticks per second, control rows per second; one row is four ticks (1/30 s)
PHYSICS_HZ = 120
CONTROL_HZ = 30
TICKS_PER_ROW = PHYSICS_HZ // CONTROL_HZ
ROW_S = 1.0 / CONTROL_HZ
#: the coding-agent board's budget: its version, decisions (= our replies) and wall clock per case (s)
BUDGET_VERSION = "coding-agent-e2e-x4-v1"
POLICY_KIND = "agent"
REPLIES = 150
WALL_S = 21600
#: our model's own time: the official wall clock less what Kit's start and the scene's build may take
EPISODE_S = 20400.0
#: once our side is done (finish) the adapter holds the robot still for so long (s of simulated time), so that
#: what was let go comes to rest and can be judged, and then stops the episode (the runner's "done" stop)
HOLD_S = 30.0
HOLD_ROWS = int(round(HOLD_S * CONTROL_HZ))
#: cameras: ours -> the observation's
CAMERAS = {"head": "head", "left_wrist": "left_wrist", "right_wrist": "right_wrist"}
IMAGE_SIZE = (640, 480)
#: the cameras the release authors in its specs (``config.cameras``): a layout's spec that has none gets these
CAMERA_SPECS = {"head": {"path": "/World/HeadCamera", "resolution": list(IMAGE_SIZE)},
                "left_wrist": {"path": "/World/RobotLeft/Asset/camera/PhysCoWristCamera",
                               "resolution": list(IMAGE_SIZE)},
                "right_wrist": {"path": "/World/RobotRight/Asset/camera/PhysCoWristCamera",
                                "resolution": list(IMAGE_SIZE)}}


def suite_of(task: str) -> str:
    for suite, tasks in SUITES.items():
        if task in tasks:
            return suite
    raise ValueError(f"{task!r} is not a Mind2Act task (one of: {', '.join(TASKS)})")


def case_id(task: str, difficulty: str, instance_id: str) -> str:
    """The id of a layout: ``CP06_easy_cp06-easy-train-000`` (instance ids repeat across cells)."""
    return f"{task}_{difficulty}_{instance_id}"


def split_key(case_id: str) -> str:
    """The order in which a cell's layouts are taken for a part (the smallest first)."""
    return hashlib.sha256((SPLIT_SALT + case_id).encode()).hexdigest()


@lru_cache(maxsize=1)
def case_list() -> dict:
    return json.loads(CASE_LIST.read_text(encoding="utf-8"))


def parse_case(case_id: str) -> tuple[str, str]:
    """(task, difficulty) of one of our cases; unknown ids are refused."""
    row = case_list()["cases"].get(case_id)
    if row is None:
        raise ValueError(f"{case_id!r} is not one of our Mind2Act cases (cases.json)")
    return row["task"], row["difficulty"]


def part_of(case_id: str) -> str:
    return case_list()["cases"][case_id]["part"]


def cases(part: str, task: str | None = None, difficulty: str | None = None) -> list[str]:
    """Our cases of a part, cell by cell in the suites' order."""
    if part not in PARTS:
        raise ValueError(f"{part!r} is not one of {', '.join(PARTS)}")
    rows = case_list()["cases"]
    order = {t: i for i, t in enumerate(TASKS)}
    chosen = [(order[r["task"]], DIFFICULTIES.index(r["difficulty"]), r["rank"], cid) for cid, r in rows.items()
              if r["part"] == part and (task is None or r["task"] == task)
              and (difficulty is None or r["difficulty"] == difficulty)]
    return [cid for *_, cid in sorted(chosen)]
