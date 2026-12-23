# EmbodiedSWE-Bench 接入

[English](README.md)

此适配对应 [EmbodiedSWE 的 Harbor 文档](https://github.com/EmbodiedSWE/EmbodiedSWE/blob/67f44e8/eval/harbor_support/README.md)
和 [RoboBench 环境接口](https://github.com/EmbodiedSWE/EmbodiedSWE/blob/67f44e8/robobench/README.md)。
上游版本为 `67f44e8a2ca51c3e133867e5e669377778e8f97d`，Harbor 为 0.24.0。

一局 HexaShell 对应一次编程会话。智能体在官方 agent 容器中迭代
`/workspace/solution/solve.py` 和辅助文件，入口为 `solve(env)`。
Harbor 将整个目录和 `/submissions` 中的快照移交给独立的 verifier。每个待评版本在每个种子上使用新的仿真进程。
所有 28 个任务共用这一接口，包含 24 个 PhysX 任务和 4 个 Newton 任务。
任务名、机器人和控制模式取自上游 [catalog.py](https://github.com/EmbodiedSWE/EmbodiedSWE/blob/67f44e8/eval/harbor_support/catalog.py)。

## 宿主环境

在 HexaShell 仓库根目录运行。准备 Python 3.12 和 `uv`，与现有策略环境分开安装。

如需把 Docker 和缓存统一放在独立的数据盘上，可在用于构建、运行和判图的每个终端选择对应的本机 Docker，再加载缓存配置。
将下面两个路径换成本机的套接字和已有数据目录。配置只对当前 shell 及其子进程生效。

```bash
unset DOCKER_CONTEXT BUILDX_BUILDER
export DOCKER_HOST=unix:///run/your-data-docker.sock
source integrations/embodiedswe_harbor/data_cache.sh /path/to/your-bench-data || exit 1
docker info --format '{{.DockerRootDir}}'
```

脚本检查数据目录与根分区分离，且 Docker 数据根和缓存目录位于同一数据分区。
Docker 镜像层、BuildKit 缓存和容器写入层由 Docker 服务端存放。宿主的临时文件、包缓存和模型资产
在数据目录下的 `embodiedswe-cache/`。使用本机现成的任务镜像时，先在所选 Docker 中核对镜像 ID。

```bash
export HEXASHELL_EMBODIEDSWE_ROOT=/path/to/EmbodiedSWE
export HEXASHELL_EMBODIEDSWE_PYTHON=/path/to/envs/bench-embodiedswe/bin/python
bash scripts/setup/setup_embodiedswe.sh /path/to/envs/bench-embodiedswe
H="$HEXASHELL_EMBODIEDSWE_PYTHON"
E="$HEXASHELL_EMBODIEDSWE_ROOT"
C="$PWD/integrations/embodiedswe_harbor/condition.yaml"
B="$E/eval/scripts/harbor_benchmark.py"
"$H" -m hexashell.benches.run --bench embodiedswe --task all --check
```

不传数据集的 `--check` 仅核对 Harbor 版本、智能体导入和 28 个任务绑定。已有官方导出时可直接跳到运行一节。
宿主上使用 HexaShell 原有的网关配置和密钥来源。密钥只供宿主网关使用，运行模型时无需把它传给任务容器。
原版 Newton 导出由 verifier 使用上游的 `VLM_JUDGE_API_KEY`。改用 6.3 Astra 时，按下文在导出前选择裁判。

## 准备官方任务

按上游文档准备 NVIDIA Docker CDI、Compose ≥ 2.24.4、对应的仿真解释器和运行时镜像。
PhysX 使用 Isaac Sim 5.1、Isaac Lab 2.3.2 及 Python 3.11，G1 还需要 Pinocchio、Pink 和 DAQP。
Newton 使用[独立环境](https://github.com/EmbodiedSWE/EmbodiedSWE/blob/67f44e8/robobench/suites/deformable/README.md)。
宿主安装脚本只安装编排依赖。上游要求用户提供含 `/opt/venv/bin/python` 的镜像，正式导出用镜像摘要固定版本。

**构建和导出都使用本目录的 [condition.yaml](condition.yaml)**。它保留冻结控制器，去掉上游默认
`staged_planning`，不授予额外工具。HexaShell 也关闭技能笔记和 ladder。
使用旧的带 skill 导出时，启动器会报错。对功能设置相同、已经通过启动验证的世界，可用本条件重新导出到新目录。

下面用单个任务演示。先将 `PHYSX_IMAGE` 设为实际的 `registry/image@sha256:…` 镜像引用。

```bash
D="$E/experiments/hexashell-bulb"
"$E/.venv/bin/python" "$B" list --validate-registry
"$H" "$B" build --task assembly.bulb --condition "$C" --worlds "$D/worlds" \
    --physx-python "$E/.venv/bin/python" --seed 0
"$H" "$B" export --task assembly.bulb --condition "$C" --worlds "$D/worlds" \
    --output "$D/tasks" --physx-image "$PHYSX_IMAGE" --seeds 0 --num-envs 1
```

`build` 在 GPU 上启动、重置并采集场景指令，需能取得 Hugging Face 上的任务资产。
全量时去掉两条命令的 `--task`，给 `build` 增加 `--newton-python "$E/env_newton/bin/python"`，
给 `export` 增加 `--newton-image "$NEWTON_IMAGE"`，保持 `--num-envs 1`。
多种子用 `export --seeds 0 1 2`。构建种子决定开发时的初始任务描述，导出的种子决定验证重复次数。

## 可选的 6.3 Astra 视觉裁判

可选用 `gpt-6.3-astra` 判断四个 Newton 任务的末帧是否合理。其余 24 个任务沿用程序评分。
官方的相机位姿、任务提示、`medium` 推理强度、严格 JSON 解析、重试、审计及合分逻辑保留。
准备工具只在新目录中复制并调整导出脚本及裁判传输，保持上游工作树和既有任务不变。
导出器会将修改后的判分文件写进校验清单。此设置与使用上游默认裁判的结果应分开报告。

在宿主机选择一个仅自己可进入的目录，Unix socket 的绝对路径要小于 108 字节。若未使用缓存脚本，先设置 `HEXASHELL_EMBODIEDSWE_CACHE` 为该目录。以下命令从仓库根目录执行。
第一个终端启动转发服务。服务使用 HexaShell 默认的 OpenAI 网关及 `api_key_file`，也可用
`HEXASHELL_API_BASE`、`HEXASHELL_API_KEY_FILE` 配置该网关和密钥文件。

```bash
J=hexashell.benches.embodiedswe.astra_judge
"$H" -m "$J" prepare "$D/astra-exporter"
"$H" -m "$J" serve "$HEXASHELL_EMBODIEDSWE_CACHE/judge/judge.sock"
```

第二个终端设好相同的 `H`、`E`、`C`、`D` 和镜像路径。用上游脚本构建世界，用新脚本导出。
在运行作业的终端中保留 `HEXASHELL_JUDGE_SOCKET`。只有 Newton 的独立 verifier 挂载 socket。
宿主只转发匹配官方四条判定提示词的 PNG 请求。此模式不需要在容器里提供真实网关密钥。

```bash
export HEXASHELL_JUDGE_SOCKET="$HEXASHELL_EMBODIEDSWE_CACHE/judge/judge.sock"
"$H" "$D/astra-exporter/eval/scripts/harbor_benchmark.py" export \
    --condition "$C" --worlds "$D/worlds" --output "$D/astra-tasks" \
    --physx-image "$PHYSX_IMAGE" --newton-image "$NEWTON_IMAGE" \
    --seeds 0 --num-envs 1 --agent-timeout-sec 5400 --rollout-timeout-sec 1800
"$H" "$B" validate "$D/astra-tasks"
```

## 运行

```bash
export HEXASHELL_EMBODIEDSWE_DATASET="$D/tasks"  # 使用上述 Astra 导出时改为 "$D/astra-tasks"
"$H" -m hexashell.benches.run --bench embodiedswe --task all --check

# 无模型冒烟。执行一次空动作程序，提交快照，走完整独立验证流程。
"$H" -m hexashell.benches.run --bench embodiedswe --task assembly.bulb --egl 0 \
    --set script="$PWD/scripts/setup/smoke_embodiedswe.py" --out results/bulb-smoke

# 一次模型开发会话
"$H" -m hexashell.benches.run --bench embodiedswe --task assembly.bulb --egl 0 \
    --set model=gpt-6.3-astra --set reasoning_effort=high --out results/bulb
```

- `--dataset` 可以代替环境变量。指定数据集的 `--check` 通过上游验证器检查内容、独立评分定义，再检查任务绑定、条件和种子，无需启动 Docker。
- `--task` 接受短名或准确的完整 preset。用 `all` 运行导出清单里的全部任务。单 GPU 串行，禁用自动重试，批量用 Harbor 管理。
  `--egl` 设置 `ROBOBENCH_GPU`。每个作业只选一张卡。
- 省略 `--seed` 使用全部导出种子。传 `--seed 0` 只能匹配恰好导出 `[0]` 的任务。
- 默认最多 100 次模型回复、14400 秒开发时间。可以用 `--set max_turns=...` 和 `--set budget_s=...` 调整。
  上游 agent 总时限始终生效。每次验证的时限、快照数量、控制器和并行轨迹数都由导出协议决定。
- Python cell 通过 `robot.read`、`write`、`run`、`test`、`look`、`submit` 与容器交互。
  `test` 创建新的开发环境，启动应用、构建、重置并调用程序。它的输出只供调试，评分器留在独立容器。
- `robot.test()` 默认等待 900 秒。Newton 首次编译渲染器和 Warp 内核可能很慢。
  可用 `robot.test(timeout_s=1800)` 给单次试跑更多时间。启动和编译仍计入开发时限，到达剩余预算时会提前停止。

## 记录和分数

作业目录打印在启动输出中。每个 trial 下的 `agent/episodes/*/` 保存提示词、调用、图像、耗时和 token。
此时尚未判分，HexaShell 的 `result.json` 把 `score` 和 `success` 记为 null。
正式结果见 `verifier/results.json`、`verifier/reward.json` 和每个种子的 `verifier/rollouts/`。
相同目录只评分一次。先跨种子平均，再依次按分数、成功率、提交先后挑选同一个版本。
分别报告所选版本的 score 和 success，两者的取值范围均为 0 到 1。

一次作业覆盖完整导出时自动运行官方严格汇总，写入作业下的 `summary.json`。
将同一导出拆成多个单任务作业时，在收齐结果后按实际目录运行下列命令。

```bash
"$H" "$B" summarize --dataset "$HEXASHELL_EMBODIEDSWE_DATASET" --job /path/to/job1 --job /path/to/job2
```

### 28 个任务各独立作答两次

下面以 `high`、单次回复上限 32768、100 次回复和 5400 秒开发上限、seed 0 为例。
两次作答分别从同一份干净任务开始。每次作答的各个快照独立验证、择优，单次验证另限 1800 秒。
最终汇总按每个任务两局的平均值计算，保留 score 和 success 两项。

```bash
for i in 1 2; do
    "$H" -m hexashell.benches.run --bench embodiedswe --task all --seed 0 --egl 0 \
        --dataset "$D/astra-tasks" --out "$D/attempt-$i" \
        --set reasoning_effort=high --set history_reasoning=false \
        --set max_tokens=32768 --set max_turns=100 --set budget_s=5400 || break
done
"$H" "$B" summarize --dataset "$D/astra-tasks" --attempts 2 \
    --job "$D"/attempt-1/embodiedswe-* --job "$D"/attempt-2/embodiedswe-*
```

该示例每轮使用一个新输出目录。多卡可以拆成单任务作业，每个 GPU 同时运行一局，最终汇总列出全部 56 个 `--job`。

模型单次回复的 `max_tokens` 包含推理 token。日志中 `finish_reason=length` 并且 `completion=reasoning` 时，
该次回复可能没有输出工具调用。复核 `events.jsonl` 中的 `calls` 和 `verifier/results.json` 中的 `status`。
官方对缺失解法的判定为 `missing_solution`，记零分。不同 `max_tokens` 的运行应分批汇总。

异常或不完整的判分没有有效 reward。保留 `verifier/error.json` 及失败日志，避免用 Harbor 默认均值填零。
