# EmbodiedSWE with Harbor

[中文](README_zh.md)

HexaShell supports the [28 RoboBench tasks](https://github.com/EmbodiedSWE/EmbodiedSWE/blob/67f44e8/eval/harbor_support/catalog.py)
in EmbodiedSWE. In one development session the agent edits and tests
`/workspace/solution/solve.py` and companion files. The entry point is `solve(env)`.
Harbor sends the final directory and snapshots in `/submissions` to a separate verifier.
It runs each distinct version in a fresh simulator process for each exported seed.

## Host setup

Use Python 3.12 and uv on the host. From the HexaShell root, set the paths to the
official [EmbodiedSWE checkout](https://github.com/EmbodiedSWE/EmbodiedSWE/tree/67f44e8)
and a dedicated Harbor environment.

```bash
export HEXASHELL_EMBODIEDSWE_ROOT=/path/to/EmbodiedSWE
export HEXASHELL_EMBODIEDSWE_PYTHON=/path/to/envs/bench-embodiedswe/bin/python
E="$HEXASHELL_EMBODIEDSWE_ROOT"
H="$HEXASHELL_EMBODIEDSWE_PYTHON"
C="$PWD/integrations/embodiedswe_harbor/condition.yaml"
B="$E/eval/scripts/harbor_benchmark.py"
bash scripts/setup/setup_embodiedswe.sh "$(dirname "$(dirname "$H")")"
"$H" -m hexashell.benches.run --bench embodiedswe --task all --check
```

Without a dataset, this checks Harbor 0.24.0, the agent import and all 28 task bindings.
The host uses HexaShell's model endpoint and API key. Keep the agent model key on the host.
The standard Newton verifier separately uses the upstream `VLM_JUDGE_API_KEY`.

## Task export

Follow the [upstream guide](https://github.com/EmbodiedSWE/EmbodiedSWE/blob/67f44e8/eval/harbor_support/README.md)
for NVIDIA Docker CDI, Compose 2.24.4 or later, assets, simulator environments and task images.
The 24 PhysX tasks use Isaac Sim 5.1 and Isaac Lab 2.3.2. The four Newton tasks use a
[separate environment](https://github.com/EmbodiedSWE/EmbodiedSWE/blob/67f44e8/robobench/suites/deformable/README.md).
Use [condition.yaml](condition.yaml) for both build and export. It keeps the frozen controller
and disables the upstream staged planning skill. The launcher rejects exports with skills.

For a single task, set `PHYSX_IMAGE` to the image reference with its digest and run the following.

```bash
D="$E/experiments/hexashell-bulb"
"$E/.venv/bin/python" "$B" list --validate-registry
"$H" "$B" build --task assembly.bulb --condition "$C" --worlds "$D/worlds" \
    --physx-python "$E/.venv/bin/python" --seed 0
"$H" "$B" export --task assembly.bulb --condition "$C" --worlds "$D/worlds" \
    --output "$D/tasks" --physx-image "$PHYSX_IMAGE" --seeds 0 --num-envs 1
```

For all tasks, omit both `--task` arguments, add `--newton-python "$E/env_newton/bin/python"`
to the build and `--newton-image "$NEWTON_IMAGE"` to the export. For multiple verifier seeds
use, for example, `--seeds 0 1 2`. The optional Astra judge uses a separate export and
should be reported separately. The [Chinese guide](README_zh.md) includes its setup.

## Validate and run

```bash
export HEXASHELL_EMBODIEDSWE_DATASET="$D/tasks"
"$H" -m hexashell.benches.run --bench embodiedswe --task all --check

# Exercise the development and verification path with a scripted agent.
"$H" -m hexashell.benches.run --bench embodiedswe --task assembly.bulb --egl 0 \
    --set script="$PWD/scripts/setup/smoke_embodiedswe.py" --out results/bulb-smoke

# Use the configured model.
"$H" -m hexashell.benches.run --bench embodiedswe --task assembly.bulb --egl 0 \
    --out results/bulb
```

The dataset check validates the export and its scoring definitions without starting Docker.
Use `--task all` to run the exported tasks serially on the selected GPU. Omit `--seed` to
use every exported seed. An explicit seed must match the entire exported seed list.
The default development budget is 100 replies and 14,400 seconds, subject to the exported
agent timeout. The agent uses `robot.read`, `write`, `run`, `test`, `look` and `submit`.

## Results

The development record in `agent/episodes/` has null score and success fields. Read
`verifier/results.json`, `verifier/reward.json` and `verifier/rollouts/` for official
results. The verifier averages over seeds before selecting one version by score, then
success rate, then submission order. A missing solution scores zero. A verifier error
leaves the trial unscored. Keep `verifier/error.json` for diagnosis.

A complete export produces the strict `summary.json` automatically. To summarize separate
jobs from the same export, supply each job directory to the upstream tool.

```bash
"$H" "$B" summarize --dataset "$HEXASHELL_EMBODIEDSWE_DATASET" --job /path/to/job1 --job /path/to/job2
```
