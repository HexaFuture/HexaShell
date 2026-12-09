# HexaShell on Mind2Act Harbor

This adapter runs HexaShell's existing model loop, Python cell kernel, robot tools
and local motion planner against the public `m2a-device/1.0` HTTP service. It uses
Harbor 0.28 and the supplied Mind2Act Harbor task format (schema 1.4). The
simulator and verifier remain unchanged.

## Build and run

Prepare the official Mind2Act package and simulator image as described in the
Mind2Act Harbor repository. Use its official v1.0.6 wheel and release-v1.0.1
assets. The package must be readable by the simulator container's UID 1234.

Build this client from the HexaShell checkout:

```sh
python3 integrations/mind2act_harbor/build_client.py \
  --devices /path/to/mind2act-harbor/m2a_server/devices \
  --tag hexashell-mind2act:harbor
```

The build uses a temporary allowlisted context: Python code, robot URDF and
self-mask geometry, prompts, dependencies and public device files. Training
layouts, task notes, local keys, run results and the Git repository are excluded.

Generate a training task with the upstream scripts:

```sh
python3 /path/to/mind2act-harbor/harbor/make_host_compose.py \
  --gpu 0 --package /path/to/package > /path/to/host.yaml
python3 /path/to/mind2act-harbor/harbor/make_task.py \
  --layout /path/to/package/train/.../layout.json \
  --client-image hexashell-mind2act:harbor --out /path/to/tasks/train-smoke
```

Without NVIDIA Container Toolkit, the upstream host generator's `--gpu N`
selects `/dev/nvidiaN`. On some hosts this device minor differs from the index
shown by `nvidia-smi`; check the `minor_number` in `nvidia-smi -q -x`. On 07 during
this smoke run, displayed GPU 4 mapped to `/dev/nvidia7`.

Use this job configuration, supplying `M2A_TOKEN` and `OPENAI_API_KEY` through the
host environment. Set `M2A_SIM_IMAGE` if the simulator image has a custom tag.

```yaml
jobs_dir: /path/to/jobs
n_attempts: 1
n_concurrent_trials: 1
environment:
  type: docker
  extra_docker_compose: [/path/to/host.yaml]
agents:
  - import_path: hexashell_agent:HexaShellAgent
    model_name: gpt-6-astra
    skip_model_parsing: true
    kwargs:
      settings:
        api_base: <OpenAI-compatible API base URL>
        reasoning_effort: high
        max_turns: 30
        budget_s: 1200
        sam3_url: ""
datasets:
  - path: /path/to/tasks
```

```sh
PYTHONPATH=integrations/mind2act_harbor harbor run -y -c /path/to/job.yaml
```

For a model-free pipeline check, add `smoke: true` under `kwargs`. The client then
looks through all cameras, commands a 5 mm motion, waits three control rows,
looks again and finishes. Inspect `cells.jsonl` as well as the official outcome:
script execution alone does not prove that the robot reached the requested pose.

The client can also run against an independently started HTTP service:

```sh
ROBOT_DEVICE_URL=http://127.0.0.1:8765 M2A_TOKEN=... OPENAI_API_KEY=... \
  python -m hexashell.benches.mind2act.harbor --out /path/to/agent-records
```

## Interface differences

- All observations come from `/spec`, `/robot/state` and the three `/camera/*`
  routes. Real measured link6 poses and published intrinsics/mounts feed the
  motion and image geometry. The existing X5 URDF matches the public device URDF.
- Actions are submitted as synchronized dual-arm rows through
  `/robot/trajectory`. The initial adapter sends one 30 Hz row per request to
  preserve the planner's feedback loop. HTTP/rendering overhead can therefore
  exceed the old in-process adapter's overhead.
- Reading images adds no actions. `finish` leaves finalization to Harbor; it
  adds no 30-second hold. Explicit `robot.wait` advances time when needed.
- Only `409` with `error=ended` and `done=true` indicates episode termination.
  Other HTTP failures and timeouts propagate; actions are never automatically
  retried. The server can return a final action's state before a subsequent
  action reports termination. Exact ticks and scores are verifier-only.
- No scene files, private physical budgets, task recipes, scores or measured
  table geometry enter the agent. Step counts are accepted submitted rows, and
  no remaining physical budget is invented. Harbor marks the table as unknown,
  so the planner does not enforce the old 0.768 m plane or infer carried-object
  support from it. Joint limits, measured obstacles and contact feedback remain
  active. Without perception, `to_world` requires a height or a second camera match.
- SAM3 is optional (`settings.sam3_url`, reachable from the client container).
  With no service, RGB viewing, calibrated projection/triangulation and motion
  work; automatic `find`/`measure` do not. This initial integration deliberately
  loads no task-specific learning notes.

## Outputs and checks

Harbor collects `agent/hexashell.log`, `agent/episodes/summary.json`, transcripts,
images and per-row records. The separate verifier collects the official
`outcome.json` and writes reward = score / 100. A valid zero score is distinct
from an infrastructure failure with no reward. Model usage is copied into the
Harbor agent context.

```sh
python -m pytest -q tests/test_mind2act_harbor.py tests/test_mind2act.py
```

The adapter tests cover calibrated image-time geometry, joint/gripper ordering,
no simulation steps on reads/finish, terminal vs infrastructure errors, no
action retries after timeouts, a complete scripted HexaShell episode, and lower
targets when the table height is unknown. The shared `Rig.table_known` defaults
to `True`, and `Snapshot.camera_calibration` defaults to `None`; only this Harbor
adapter opts into the new behavior.

## Validation (2026-12-09)

Using official Mind2Act v1.0.6 and Isaac Sim 5.1, one easy training layout was
selected per task in the existing case-index order. The runs used gpt-6-astra,
high reasoning, at most 30 model replies and 1200 seconds, without SAM3 or task
notes. Final results covered all 30 tasks:

| Check | Result |
| --- | --- |
| Harbor integration and official validity | 30 / 30 passed |
| Task scores | 15 at 100; CP06 at 10, CP10 at 5, PR5 at 30; 12 at 0 |
| Adapter, existing Mind2Act, motion and vision tests | 124 passed |
| Other benchmark adapters, camera, clearance and dual-arm CPU tests | 117 passed |
| Supplied HTTP server's CPU tests | 68 passed |
| Official source and layout integrity | 456 Python files match the wheel; all 30 layout hashes match |
| Final artifact audit | Action/tick accounting and score/reward agree; 1191 saved image headers match calibration |

The client packages `robot_model.npz`, which calibrated point localization uses
to recognize pixels on the robot itself. M1 exposed the old fixed table-height
constraint; its corrected run executed targets at z=0.682 m and 0.690 m. CP06
needed a retry after a shared GPU ran out of memory during startup. The batch
therefore has 32 attempts, with original records preserved. Runs already started
before the table-height fix kept their image; M1 and subsequent tasks used the
fix, and per-attempt image versions are recorded in the manifest.

The cross-benchmark tests cover RoboCasa, LIBERO, RoboTwin, LIBERO-Pro 2,
RoboColiseum cameras and shared motion. Five mocked-model episode tests initially
failed because the isolated test container lacked an API-key placeholder; they
failed identically on the unmodified checkout and passed after supplying a dummy
value with networking disabled. Other benchmarks' full GPU evaluations were not
repeated.

These are integration checks on training samples. A valid result can have zero
score or end at the model's time budget. The final task-card wording was also
aligned with the unknown-table behavior after this batch; it has CPU coverage
but was not used for another GPU run.

Detailed results, configuration, provenance and repeatable launchers are
machine-local artifacts; like credentials, they are outside the source repository.
