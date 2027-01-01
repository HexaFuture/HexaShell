<h1 align="center"><a href="assets/wechat-group.png"><img align="right" src="assets/wechat-group.png" width="114" alt="HexaShell WeChat group, click to enlarge"></a>HexaShell <picture><source media="(prefers-color-scheme: dark)" srcset="assets/hexafuture-logo-dark.png"><source media="(prefers-color-scheme: light)" srcset="assets/hexafuture-logo-light.png"><img src="assets/hexafuture-logo-light.png" alt="HexaFuture" height="34" align="absmiddle"></picture></h1>

<p align="center">
  <strong>A Universal Harness for Robot Coding Agents in Simulation and the Real World</strong>
</p>

<p align="center">
  <a href="https://arxiv.org/pdf/2610.23479">📄 Paper PDF</a> ·
  <a href="https://hexafuture.ai">🌐 Homepage</a> ·
  English · <a href="README_zh.md">简体中文</a>
</p>

<p align="center"><img src="assets/paper-figure-1.png" alt="HexaShell results on RoboDojo, RoboColiseum, RoboCasa365 and RoboTwin 2.0, shared tools and HexaRUA-27B training results" width="960"></p>

<p align="center"><sub><b>HexaShell on four simulated benchmarks.</b> The left panel compares HexaShell with the best other
entry on each leaderboard. RoboColiseum reports a score out of 100. The other benchmarks report success rates (%).
In this figure, HexaShell uses skills on RoboColiseum and RoboTwin 2.0 and runs without them on RoboDojo and RoboCasa365.
The right panel shows the shared tools, <a href="#results">results</a> and <a href="#training">HexaRUA-27B</a>.</sub></p>

---

## 📰 News

- 🚀 **Coming soon** — Our RUA model and technical report.
- 🔥 **2026-12-23** — **HexaShell 1.6** reduces episode time by about **50%** with the GPT-Astra API and by about **20%**
  with our locally hosted, fine-tuned 27B model. The agent writes code for a whole phase in one call and checks
  the most promising paths first to avoid unnecessary dry runs. HexaShell replaces older images with text captions
  to send less data and executes complete Python statements as the model streams the rest of the code.
- 🎉 **2026-12-17** — Our paper on [HexaShell-0.5 (URAI)](https://arxiv.org/abs/2609.39018) was accepted at **ICLR 2027**.
- 🏆 **2026-12-14** — HexaShell took **first place** on the [RoboColiseum Season II leaderboard](https://robocoliseum.ai/robocoliseum/leaderboard?season=season2&model_type=all)
  with **54.08/100** overall, 11.77 points ahead of Auriga ([scores by board](#robocoliseum-eval)).
- 🏆 **2026-11-30** — HexaShell ranked **#1 on [RoboDojo-Agent\*](https://robodojo-benchmark.com/leaderboard#agent)**,
  the mixed ranking. The official evaluation gave it a score of **89.80** and a success rate of **87.52%** (excluding Open).
- 🔥 **2026-11-25** — Code update. New adapters, prompts and skills: RoboColiseum Seasons I and II (AgiBot G2 and G1, ARX
  and AgileX arms, Wuji hands), SIMPLE (Unitree G1), DexJoCo-X (Franka arms with Wuji hands), LIBERO-Pro 2.0, and a real
  Franka FR3. A [guide](docs/adding_benchmarks_and_robots.md) with which a coding agent adapts HexaShell to a new benchmark
  or robot with one prompt. We also added [results for our fine-tuned 27B model](#training).
- 🏆 **2026-11-10** — HexaShell is **#1 on the [RoboColiseum Season I leaderboard](https://robocoliseum.ai/robocoliseum/leaderboard?season=season1&model_type=all)**,
  **98.45** overall ([details](docs/more_results.md#robocoliseum1)).
- 🔥 **2026-11-03** — HexaShell is released: one task-agnostic harness with general tools for seeing and moving, on four
  simulated benchmarks and on real robots. The earlier version HexaShell-Preview on the RoboDojo leaderboard stays
  available on the branch [`v1.0`](https://github.com/HexaFuture/HexaShell/tree/v1.0).
- 🏆 **2026-11-01** — HexaShell ranked **#1 on the [RoboCasa365 leaderboard](https://robocasa.ai/leaderboard.html)**.
  This [earlier evaluation](#casa-earlier) used task skills and simulator depth on 1,500 episodes (85.6% success).
- 🏆 **2026-10-19** — HexaShell-Preview (1.0) is released; it reaches the top of the RoboDojo
  leaderboard: success rate 46.9%, progress score 53.2 in RoboDojo's official evaluation.

## Our Related Work

| Project | Paper | Code |
|---|---|---|
| **URAI (HexaShell-0.5)** | [Make Code as Policy Great Again: Frontier Agents Write, Call, and Evolve Robot Tools](https://arxiv.org/abs/2609.39018) · **Accepted at ICLR 2027** | [URAI](https://github.com/HexaFuture/URAI) |
| **EmbodiedLab** | [EmbodiedLab: Beyond Manipulation, Benchmarking Embodied Agents That Act to Know](https://arxiv.org/abs/2610.35385) | [EmbodiedLab](https://github.com/HexaFuture/EmbodiedLab) |

<a id="settings"></a>

## 🤖 One harness, many benchmarks and robots

HexaShell connects a vision language model to a robot: the model writes one Python cell per turn, the cell calls the
robot API, and the model reads the printed results and the pictures. **The agent loop, the sandbox and the core of the
robot API are the same in every row of this table; only a thin adapter and a prompt that describes the robot change.**
Arms with parallel grippers share their motion calls; a moving base, a waist, walking, fingers and a movable camera each
add the calls they need. There is no trained policy and no demonstration data.

| Body | Benchmark or robot | Simulator | Cameras | HexaShell |
|---|---|---|---|---|
| **Two arms** | [RoboDojo](#robodojo-eval): two ARX X5 arms | Isaac Sim | head and wrists, RGB | **93.2%** success, score 94.6 (agent-track rules, no skills, GPT-6.3-Astra) |
| | [RoboTwin 2.0](docs/more_results.md#robotwin): two ARX X5 arms | SAPIEN | head and wrists, RGB | [results](docs/more_results.md#robotwin) |
| | [Mind2Act World](#mind2act-eval): two ARX X5 arms | Isaac Sim | head and wrists, RGB | **66.7%** with skills on public validation layouts (not admitted by its official evaluation) |
| **Humanoid** | [RoboColiseum Season II](#robocoliseum-eval): AgiBot G2 driving its base, AgiBot G1; also the two-arm ARX and AgileX robots | Genie Sim 3.6 (Isaac Sim, Newton, libuipc, MuJoCo) | head and wrists, RGB-D | **#1** overall, **54.1** with skills (GPT-6.2-Astra) |
| | [RoboColiseum Season I](docs/more_results.md#robocoliseum1): AgiBot G2, two arms and a waist | Genie Sim 3.5 (Isaac Sim) | head and wrists, RGB-D | [results](docs/more_results.md#robocoliseum1) |
| | [SIMPLE](#simple-eval): Unitree G1, walking, three-finger hands | MuJoCo, rendered by Isaac Sim | movable gaze camera, RGB-D | **131/150** with skills |
| **One arm** | [LIBERO-Pro 2.0](docs/more_results.md#liberopro2): Franka Panda | MuJoCo | front and wrist, RGB | [results](docs/more_results.md#liberopro2) |
| | [LIBERO-PRO](docs/more_results.md#liberopro): Franka Panda | MuJoCo | front and wrist, RGB-D | [results](docs/more_results.md#liberopro) |
| **Arm on a wheeled base** | [RoboCasa365](#robocasa-eval): PandaOmron | MuJoCo | left, right and wrist, RGB (stereo depth) | **79.2%** without skills (GPT-6.2-Astra) |
| **Dexterous hands** | [DexJoCo-X](#dexjoco-eval): one or two Franka Panda arms with five-finger, 20-joint Wuji hands | MuJoCo | scene and wrists, RGB-D | 286/300 without skills, **297/300** with them |
| | [RoboColiseum Season II](#robocoliseum-eval), `dexmanip` board: AgiBot G2 with two Wuji hands | Genie Sim 3.6 | head and wrists, RGB-D | **45.8** on this board, same entry |
| **Programming** | [EmbodiedSWE](#embodiedswe-eval), 28 tasks | PhysX and Newton | RoboBench API in Harbor | [Setup and verification](integrations/embodiedswe_harbor/README.md) |
| **Real robots** | [Two PiPER-X arms](#real-robot-urai) through URAI | – | head and wrists, RGB-D | **76/90** over nine tasks, no skills |
| | [Franka FR3](#real-robot-fr3), single arm | – | external and wrist, RGB-D | **41/50** over five tasks, no skills |

<sub>GPT-6-Astra unless stated; Claude Opus 5.5 on the real robots. The RoboColiseum scores in this table come
from its official platform. We ran the other evaluations. A skill is an optional page of guidance for a task. See <a href="#results">Results</a>
for episode counts, protocols and comparisons.</sub>

### Adapt it to your benchmark or robot with one sentence

[docs/adding_benchmarks_and_robots.md](docs/adding_benchmarks_and_robots.md) describes everything a new setting needs:
how the harness is structured, the protocol to settle first, the existing adapter to start from, the files to write,
how prompts and skills are learned in rounds, and the tests and acceptance checks, for simulated benchmarks and for real
robots. It is written so that the work can be handed to a coding agent (Claude Code, Codex, ...). Open this repository in
the agent and say, for a benchmark:

```text
Following docs/adding_benchmarks_and_robots.md, adapt HexaShell to <benchmark> (<repository URL or local path>).
Write an adaptation plan and a learning plan first, and wait for my confirmation before writing code.
```

and for a real robot:

```text
Following docs/adding_benchmarks_and_robots.md, adapt HexaShell to <robot> (arms: ..., hand: ..., cameras: ...,
control interface: ...). Write an adaptation plan and a learning plan first. Start with the service's simulator and its
read-only mode, and do not move the robot before I say so.
```

The agent answers with the two plans. The adaptation plan settles the tasks, the robot, the cameras, the limits, what the
benchmark's rules let the agent be given, the template and the files; the learning plan settles which episodes are for
learning, for validation and for the test, how many rounds there are, and what a round costs. After your confirmation it
writes the adapter, its tests and the prompt.

## 🧩 Overview

Agents built on vision language models (VLMs) can control robots by writing code. The strongest of them write code for
each task over many rounds of trial and error. Such code tends to fit the benchmark on which it was tuned, can exploit the
benchmark's shortcuts, and is costly to move to a new benchmark or robot. HexaShell is a harness whose robot API, agent
loop and sandbox are shared across all tasks. At each turn the model writes one Python cell that calls this API. With
camera geometry, the API turns pixels and SAM 3 outlines into 3-D positions, so the model never has to guess a distance.
Task-specific input is limited to an optional skill, typically about a page of guidance that an analysis agent drafts from
the records of earlier runs and a person reviews.

- **A small set of general tools.** The model acts through 14 calls shared by all tasks: motion (`goto`, `gripper`, `home`,
  `wait`), perception (`look`, `find`, `measure`, `to_world`, `to_pixel`) and state (`task`, `state`, `things`, `image`,
  `camera`). `robot.goto` moves an arm, `robot.find(camera, "bottle")` segments objects with SAM 3, `robot.measure(mask)`
  locates them in 3-D with an error estimate. The API is designed with a language model as its user: every motion can be
  checked with a dry run before it consumes steps, results report problems first, and errors state what to change. Looking
  and thinking cost no steps. In a paired ablation on 420 RoboDojo episodes, the success rate falls from 67.8% to about 41%
  when the model has no way to turn pixels into 3-D positions, whether or not it has the outlines of SAM 3.
- **One harness for many settings.** Without skills, HexaShell reaches 93.2% success on RoboDojo under the agent
  track's rules (GPT-6.3-Astra) and 79.2% on RoboCasa365 (GPT-6.2-Astra). On real robots, Claude Opus 5.5 completes
  117 of 140 episodes across 14 tasks.
- **Task skills** can describe a success condition, a parameter learned through contact or the order of steps.
  With skills, HexaShell scores 54.1 on RoboColiseum Season II and reaches 96.8% success on RoboTwin 2.0 in randomized scenes.
- **Learning from simulation.** The shared API lets us train [HexaRUA-27B](#training) on successful episodes from three
  benchmarks. After supervised fine-tuning on simulated trajectories, the model completes 21 of 30 real-robot episodes.
- **Against HexaShell-TaskTools** (1.0, branch `v1.0`, listed as HexaShell-Preview on the RoboDojo leaderboard), an earlier
  version of our agent that supplied task knowledge as tools written for each task. After each failed episode, an optimizer
  agent wrote or repaired the task's tools; its 769 rounds left 327 task commands in about 78,000 lines of Python, which
  were then frozen. Re-run after freezing, they pass only 152 of the 420 development episodes on which they were built
  (36%). The table shows the agent track's progress score and success rates (%) overall and by dimension. RoboDojo
  evaluated TaskTools on hidden layouts. We evaluated HexaShell on public layouts with the same model.

  | System | Written per task | Success rate | Score | Generalization | Precision | Long-Horizon | Memory |
  |---|---|---|---|---|---|---|---|
  | HexaShell-TaskTools (1.0), GPT-6-Astra | 327 tool commands, ~78,000 lines of Python | 44.8 | 52.0 | 34.5 | 32.0 | 31.5 | 81.0 |
  | HexaShell, GPT-6-Astra | nothing | **74.0** | **79.0** | **66.4** | **67.1** | **64.2** | **98.3** |

  The ranking also holds on 420 public episodes of seed 0: the frozen tools pass 157, HexaShell (GPT-6-Astra) 284 without
  skills and 351 with them. The two versions also differ in the loop, perception, motion and prompt, so this shows that
  general tools beat tools written for each task, not which change matters most.

This repository holds the code, prompts and skills behind the results below, except our RoboCasa365 skills and the
prompt and the skills of two [earlier RoboDojo runs](#robodojo-skills). Development records (episode records, analyses,
earlier versions of the skills and prompts) are not included.

## 🔍 How it works

<p align="center"><img src="assets/paper-figure-2.png" alt="How HexaShell works" width="960"></p>

<p align="center"><sub><b>Overview.</b> Each robot has its own adapter and prompt description. At each turn the model writes a Python cell that runs in a
sandbox. The robot API converts pixels to 3D positions and moves the arms. Blue arrows show calls and green arrows
show results returned to the model.</sub></p>

- **What the model sees**: the system prompt (`prompts/<setting>/`, six parts: rules, world, API, seeing, acting,
  checking); a task card with the instruction, the step budget, the start pose and the start pictures, on RoboDojo also
  the benchmark's official description and scoring of the task, and the task's skill when skills are on (`skills/`); then
  the output of each cell and the pictures it asked for.
- **What it does not see**: the simulator's state. The agent gets the benchmark's RGB(-D) cameras, the camera parameters,
  proprioception, the instruction and the budget; success is judged by the benchmark's own check. The robot's own pixels,
  which measurements leave out, are drawn from its geometry at the joint readings (RoboDojo, RoboCasa365, LIBERO-Pro
  2.0, RoboColiseum, the real robots) or taken from the renderer's segmentation of the robot's own parts (the other
  benchmarks).
- **Budgets**: the benchmark's step limit (control steps), plus limits on replies and wall-clock time per episode.
  Thinking and looking cost no steps.

<a id="results"></a>

## 📊 Results

The table reports success rates (%) and labels scores separately. All scores are out of 100. The
[paper](https://arxiv.org/pdf/2610.23479) compares our results with leaderboard entries. Each benchmark has its own
evaluation protocol, and the test episodes can differ between methods.

| Benchmark | Episodes | Without skills | With skills | Other results |
|---|---|---|---|---|
| [RoboDojo](https://robodojo-benchmark.com/leaderboard#agent), 34 agent-track tasks on public layouts ([details](#robodojo-eval)) | 1,020 | **93.2**, score **94.6** (GPT-6.3-Astra) | disallowed | HyperBrain-RSI\* 86.1, HERON-WorldRUA 82.8 |
| [RoboColiseum Season II](https://robocoliseum.ai/robocoliseum/leaderboard?season=season2&model_type=all), official evaluation, 50 configurations ([details](#robocoliseum-eval)) | 1,200 | – | **54.08/100** (GPT-6.2-Astra) | Scores out of 100 for Auriga (42.3) and the organizers' GPT-6.2-Astra baseline (27.4) |
| RoboColiseum Season II, local test, 48 configurations ([per-task results](docs/robocoliseum_s2_gpt63_no_skills.md)) | 296 | **43.92%** (130/296, GPT-6.3-Astra) | – | Mean episode score including partial credit **53.50/100** |
| [RoboCasa365](https://robocasa.ai/leaderboard.html), 50 tasks, `pretrain50` seeds 20–39 ([details](#casa-pretrain50)) | 1,000 | **79.2** (GPT-6.2-Astra, stereo depth) | – | Cog-WM LHMM 65.2 |
| [SIMPLE](https://github.com/physical-superintelligence-lab/SIMPLE) (Unitree G1): five tasks, the official test episodes ([details](#simple-eval)) | 150 | – | **87.3** within the official step limits, 94.7 within 45 s | – |
| [DexJoCo-X](https://github.com/dexjoco-x/DexJoCo-X-public) (Wuji hands): six tasks, the first 50 official test seeds of each ([details](#dexjoco-eval)) | 300 | 95.3 | **99.0** | – |
| [Mind2Act World](https://github.com/Mind2Act/Mind2Act_World), 29 tasks × three difficulties, two public validation layouts each, CP07 left out ([details](#mind2act-eval)) | 174 | – | **66.7** (the official evaluation admits no skills) | – |
| Real robots: 14 tasks × 10 episodes ([details](#real-robots)) | 140 | **83.6** (117/140; PiPER-X 76/90, Franka FR3 41/50; Claude Opus 5.5) | – | – |

- **Evaluation protocols.** RoboColiseum's organizers ran and scored the GPT-6.2-Astra submission. We evaluated GPT-6.3-Astra locally. Our RoboDojo test uses 30 public
  episodes per task and our RoboCasa365 test uses 20. The official protocols use 150 and 50 respectively. All three
  benchmarks use reasoning effort `xhigh`. SIMPLE, DexJoCo-X and Mind2Act World use GPT-6-Astra at `high`. Our Mind2Act
  World evaluation uses public validation layouts with clean backgrounds; the official one uses hidden layouts, clean
  and randomized, without skills.
- **Leaderboards.** The paper uses the 15 December 2026 standings for RoboDojo and RoboCasa365 and 17 December for
  RoboColiseum. RoboDojo marks entries that only join the mixed ranking with an asterisk (\*).
- **More results.** See [RoboTwin 2.0, LIBERO-Pro 2.0, LIBERO-PRO and RoboColiseum Season I](docs/more_results.md).

**What perception contributes.** RoboDojo, the 420 episodes of seed 2, GPT-6-Astra at `high`, no skills, with calls removed
from the API and from the prompt (success rate over five dimensions, with Open):

| Perception | SAM 3 outlines | Geometry calls | Camera models | Success rate | Successes |
|---|:-:|:-:|:-:|---|---|
| Full system | ✓ | ✓ | ✓ | **67.8** | 278 |
| Without SAM 3 | – | ✓ | ✓ | 62.8 | 257 |
| SAM 3 without geometry | ✓ | – | – | 41.8 | 169 |
| Pictures only | – | – | – | 40.2 | 165 |

<a id="training"></a>

### HexaRUA-27B

We trained a robot-use agent (RUA) from Qwen3.8-27B. For supervised fine-tuning (SFT), we combined 10,698 successful
HexaShell trajectories from RoboDojo, RoboCasa365 and RoboTwin 2.0 with general instruction data. We then used group relative policy
optimization (GRPO) on RoboDojo. The [paper](https://arxiv.org/pdf/2610.23479) reports the following success rates (%)
without task skills.

| Model | RoboDojo, agent track | RoboCasa365 | RoboTwin 2.0 |
|---|---:|---:|---:|
| Qwen3.8-27B | 16.5 | 5.3 | 43.2 |
| HexaRUA-27B-Dojo (SFT on RoboDojo alone) | 28.1 | 14.4 | 52.3 |
| HexaRUA-27B (SFT on all three) | 31.5 | **20.4** | **69.2** |
| HexaRUA-27B (SFT + GRPO) | **39.6** | – | – |

- **RoboDojo.** The agent track averages four dimensions across 34 tasks. The model test set has 1,020 episodes on
  seeds 0–2 and layouts 30–39 (20–29 for three tasks). GRPO raises the progress score from 38.0 to 47.1. Of the
  1,018 episodes shared by the SFT and GRPO runs, 167 changed from failure to success and 79 from success to failure.
- **Other benchmarks.** The model tests use 1,500 RoboCasa365 episodes (seeds 20–49) and
  [750 RoboTwin 2.0 episodes](docs/more_results.md#robotwin).
- **Transfer to real robots.** On six tasks with five trials each across three dual-arm PiPER-X robots, Qwen3.8-27B
  completed **3/30** trials. HexaRUA-27B fine-tuned on simulated trajectories alone completed **21/30** and
  HexaRUA-27B-Real fine-tuned on real-robot trajectories completed **23/30**.

The model weights and training data are not included in this repository.

## Requirements

- Linux with NVIDIA GPUs. RoboDojo and Mind2Act World (Isaac Sim 5.1), RoboTwin (ray-traced cameras), SIMPLE and local
  RoboColiseum runs (Isaac Sim) need RTX GPUs; we ran them on RTX 4090s. RoboCasa, LIBERO-PRO, LIBERO-Pro 2.0 and
  DexJoCo-X render with MuJoCo's EGL backend on any NVIDIA GPU. RoboColiseum's online evaluation needs no simulator and only a GPU for SAM 3.
- A streaming model endpoint and its API key. HexaShell supports Chat Completions by default, OpenAI Responses
  with `HEXASHELL_API_PROTOCOL=responses`, and Anthropic Messages for [Claude](#using-claude).
- The policy environment: Python 3.11 with [requirements.txt](requirements.txt).
- SAM 3 for segmentation: torch 2.7 with CUDA, [sam3](https://github.com/facebookresearch/sam3) and its checkpoint
  `sam3.pt` (gated on Hugging Face: [facebook/sam3](https://huggingface.co/facebook/sam3)). One service per machine
  serves all episodes. The real robots do not use it.
- For RoboDojo: RoboDojo with its simulator environment, assets and XPolicyLab, installed as RoboDojo's
  documentation describes, and conda (RoboDojo's scripts activate environments with `conda activate`).
- For the other benchmarks: their simulator environments ([below](#other-benchmarks)).
- For the real robots: a running [URAI](https://github.com/HexaFuture/URAI) service with the
  [additions for HexaShell](#real-robot-urai), or the Franka FR3 service of this repository ([Real robots](#real-robots)).

## Setup

```bash
git clone --recurse-submodules https://github.com/HexaFuture/HexaShell.git && cd HexaShell
                                        # third_party/: RoboCasa and robosuite (only the RoboCasa port uses them)
conda create -n hexashell python=3.11 -y && conda activate hexashell
pip install -r requirements.txt         # the policy environment (POLICY_ENV)
python -m pytest -q tests               # no simulator or GPU needed
```

1. **SAM 3.** Install torch 2.7.0 and torchvision 0.22.0 with CUDA, `timm` and `sam3` (from its repository), in this
   environment or another one; download `sam3.pt` to `checkpoints/sam3.pt` (or set `SAM3_CHECKPOINT_PATH`).
   sam3 0.1.0 also needs `einops`, `pycocotools` and `psutil`, which it does not declare, and `setuptools<81` (it
   imports `pkg_resources`). The checkpoint is gated: request access to `facebook/sam3` on Hugging Face first.
2. **Machine settings.** `cp config/env.example.sh config/env.sh` and edit the paths in it: the RoboDojo checkout
   (`ROBODOJO_ROOT`), the two environments RoboDojo activates (`POLICY_ENV`, `EVAL_ENV`), SAM 3's Python and
   checkpoint, and the benchmark environments. The scripts read `$HEXASHELL_ENV` when it is set, else
   `config/env.sh` (git-ignored). The template puts `TMPDIR` under `/tmp`; where `/tmp` is small, point it at a disk
   with room before installing (pip unpacks the torch and CUDA wheels there, several GB). A single episode renders on
   the GPU `HEXASHELL_EGL_DEVICE` names (or `--egl`).
3. **The model's key.** Put it in `~/.config/hexashell/api-key` (one line, `chmod 600`), or in `$OPENAI_API_KEY`.
   The key stays in the episode driver; the process that runs the model's cells never gets it. Never commit it.
4. **The model endpoint** (required: there is no default). Set `api_base` (and `model`, if yours differs) in
   [xpolicylab/HexaShell/deploy.yml](xpolicylab/HexaShell/deploy.yml) for RoboDojo and in
   [config/benches.yml](config/benches.yml) for the other benchmarks. Both hold the placeholder
   `https://api.example.com/v1`. `bash scripts/gateway_ping.sh` sends one tiny request to the endpoint of
   benches.yml.
5. **Direct connections.** The websocket between RoboDojo's simulator and the policy server, and the model API, must
   not go through an HTTP proxy; `config/env.example.sh` unsets the proxy variables.
6. **Start the SAM 3 service** (once per machine; its port must match `sam3_url` in deploy.yml and benches.yml):

   ```bash
   bash scripts/sam3_service.sh start 0 18300     # GPU 0, port 18300
   bash scripts/sam3_service.sh status 18300
   ```

### RoboDojo

Install RoboDojo as its documentation describes (the simulator environment with Isaac Sim 5.1, the assets, and
XPolicyLab, which its install script clones into the checkout). The agent-track runs need RoboDojo `fbfbbcb` or later,
whose observations carry the official description of the task; we tested with `fbfbbcb` and XPolicyLab `30b2d4a`, and the
earlier runs with `09bd5f5` and `53c5da5`. Then link the policy into XPolicyLab (a symlink, not a copy: the policy finds
the `hexashell` package through it):

```bash
ln -s "$PWD/xpolicylab/HexaShell" "$ROBODOJO_ROOT/XPolicyLab/policy/HexaShell"
```

`scripts/run_one.sh` and `scripts/batch.sh` run chosen layouts of a seed; for that, RoboDojo needs a small change
(an environment variable `ROBODOJO_LAYOUT_IDS`, read by its seed manager; the patch applies to `09bd5f5`, `fbfbbcb` and
`c3af1ac`). RoboDojo's own evaluation does not need it:

```bash
git -C "$ROBODOJO_ROOT" apply "$PWD/scripts/patches/robodojo-layout-ids.patch"
```

<a id="other-benchmarks"></a>

### The other benchmarks

Each benchmark runs in its own Python environment (their Python, numpy and simulator versions differ from the
policy's). The scripts in [scripts/setup/](scripts/setup/README.md) build four of them inside the checkout by default
(`.venvs/`, `.bench-data/`; both git-ignored) and are safe to rerun:

```bash
bash scripts/setup/setup_robocasa.sh    # CPython 3.12 venv, the submodules patched, bench-env.sh (assets: below)
bash scripts/setup/setup_libero.sh      # CPython 3.11 venv, LIBERO-PRO sources and assets, env.sh
bash scripts/setup/setup_robotwin.sh    # CPython 3.11 venv, torch cu128, cuRobo built locally, assets, env.sh
bash scripts/setup/setup_dexjoco_x.sh   # the release's environment from its locks (MuJoCo 3.4.0), env.sh
```

LIBERO-Pro 2.0, SIMPLE and Genie Sim (RoboColiseum) have installers of their own; [scripts/setup/README.md](scripts/setup/README.md)
gives the steps and the environment files. Mind2Act World is installed into Isaac Sim 5.1's Python as its own quick start
describes ([below](#mind2act-eval)).

Behind a slow proxy, `INDEX=<a PyPI mirror> bash scripts/setup/setup_robocasa.sh` takes the packages from a mirror.
RoboCasa's kitchen assets are downloaded with RoboCasa's own script, which asks before it starts:
`.venvs/bench-robocasa/bin/python -m robocasa.scripts.download_kitchen_assets --type all`. All of them are needed (the
kitchens use the generative textures too): about 11 GB of archives, 23 GB unpacked. On a slow link, fetching the
same archives with a multi-connection downloader and unpacking them where the script would is much faster.
A host without glvnd's `libEGL.so.1` and `libOpenGL.so.0` needs them added to `bench-env.sh` as the comment there
describes; `setup_robocasa.sh` rewrites `bench-env.sh`, so add them again after a rerun. Then point
`HEXASHELL_<BENCH>_PYTHON` and `HEXASHELL_<BENCH>_ENV` in `config/env.sh` at the environments (the template has the
default paths). Versions, and our changes to RoboCasa, are listed in [THIRD_PARTY_VERSIONS.md](THIRD_PARTY_VERSIONS.md).

## Configuration

| What | Where | Notes |
|---|---|---|
| Machine paths | `config/env.sh` (from `config/env.example.sh`) | read by all scripts; `$HEXASHELL_ENV` names another file |
| Agent settings for RoboDojo | `xpolicylab/HexaShell/deploy.yml` | endpoint, model, effort, skills, replies and time per episode, picture window, motion profile, SAM 3 address |
| Agent settings for the other benchmarks | `config/benches.yml` | the same names, over each benchmark's own limits (RoboCasa365: 60 replies for atomic tasks, 100 for composite ones; LIBERO-PRO, LIBERO-Pro 2.0 and RoboTwin 2.0: 40; SIMPLE: 60; DexJoCo-X: 50; all: 2 h) |
| Per-run overrides | `HEXASHELL_<NAME>=value` | any setting, e.g. `HEXASHELL_SKILLS=yes`, `HEXASHELL_MAX_TURNS=6`, `HEXASHELL_MODEL=...` |
| One benchmark episode | `python -m hexashell.benches.run ... --set name=value` | overrides all of the above |
| The model's key | `~/.config/hexashell/api-key` or `$OPENAI_API_KEY` | `api_key_file` in the settings names another file |

For RoboDojo, `deploy.yml` defaults to `gpt-6.2-astra`, effort `xhigh`, `max_tokens` 32000, skills off and a 20/10 picture
window. Set `HEXASHELL_MODEL=gpt-6.3-astra` for the model in Table 1 of the paper. The runs used different versions of the
harness and prompt. Two earlier runs with GPT-6-Astra used a 20/14 window and the wiki's
scoring table in the task card (`ladder: true`), without and with skills (`skills: true` adds
`skills/robodojo/<task>.md` where there is one; none are included).

`benches.yml` defaults to `gpt-6.2-astra`, effort `high`, skills off and a 20/10 picture window. For the RoboCasa365 result
in Table 1, use `--set reasoning_effort=xhigh --set max_tokens=32000`. For results with GPT-6-Astra, select
`--set model=gpt-6-astra`. Use `--set skills=yes` to enable skills. LIBERO-PRO and RoboTwin 2.0 used a 20/14 window
(`images_max=20`, `images_low=14`). The [earlier RoboCasa365 runs](#casa-earlier) used effort `xhigh`, with a 20/14
window with skills and 50/30 without.

**Model API.** OpenAI and Skydive use `<api_base>/chat/completions` by default. To use `<api_base>/responses`,
set `api_protocol: responses` or export `HEXASHELL_API_PROTOCOL=responses`.

In Responses mode, requests use `store=false`. HexaShell saves each turn's `response.output` in the local transcript
as `_responses_output` and resends it in order before tool results and new images. Encrypted reasoning stays opaque.
To keep only messages and tool calls, set `HEXASHELL_PRESERVE_REASONING_OUTPUT=0`.

Both configurations now sample views evenly when the picture window fills, keeping the initial views pinned.
The previous default was 90/60. Set `HEXASHELL_IMAGES_MAX=0` to disable picture limits.
On RoboDojo and RoboColiseum Season II, OpenAI and Skydive streams can execute complete Python statements
before the reply ends. An interrupted reply may already have moved the robot in simulation. Set
`HEXASHELL_STREAM_EXEC=0` to wait for the full reply. Real robots always wait for a complete cell.

`two_hands: true` adds `robot.both`, which moves both arms in the same actions at the cost of the longer motion (RoboDojo;
on the URAI robots it is always there). It was off in the reported runs.

**Context compaction.** Before a conversation outgrows the model's context window, the model sums it up and the summary
takes its place, after the local compaction of OpenAI's Codex (`hexashell/runtime/compaction.py`, called by
`Episode._compact`). The window defaults to 262144 tokens (256k, request and reply together: the context of a
self-hosted model on vLLM), whatever the model.
- The next request's size is the gateway's token count for the last request plus an estimate of what was added since
  (4 bytes of text per token, 1844 tokens per picture, as in Codex).
- Compaction starts at 90% of the window (`compact_limit` can set it lower), and always leaves room for the reply
  (`max_tokens`) and the summary prompt. A request the gateway still refuses as too long is compacted and sent again.
- The same model writes the summary from the whole conversation plus Codex's compaction prompt, extended with what a
  robot task must hand over: measured positions and sizes, the Python variables that hold them, and what was tried and
  failed. The tools are sent with `tool_choice` none; if the summary request is itself too long, the oldest replies
  are dropped until it fits.
- The conversation then becomes the system prompt, the task card (with its first pictures) and one user message: the
  summary and a line on the progress so far. The Python session, the robot and the scene are untouched.
- Without a summary (a failed request, or no text in the reply), the oldest replies are dropped instead, keeping the
  newest within about 64k tokens.
- Settings: `context_window` (0 turns compaction off) and `compact_limit` (0 = 90% of the window), in deploy.yml and
  benches.yml or as `HEXASHELL_CONTEXT_WINDOW` / `HEXASHELL_COMPACT_LIMIT`. Each compaction is a `compaction` event in
  `events.jsonl`, and the conversation before it is kept as `transcript_before_compaction_N.json`.

<a id="using-claude"></a>

### Using Claude

With `api: anthropic`, the same loop talks to an Anthropic Messages endpoint (`<api_base>/messages`, streamed); the
prompts, tools and records are unchanged.

- Thinking is adaptive, its depth set by `reasoning_effort`. With `thinking_display: summarized` (the default) the
  records hold a summary of it; `omitted` returns none.
- Each reply's content blocks (signed thinking, text, tool calls) are kept as they are and sent back with every later
  request, so the model continues from its own reasoning.
- `ca_file` names a private CA when the endpoint's certificate needs one.
- Pictures: Claude's thinking blocks are bound to the conversation before them. When the picture window drops an old
  picture, the replies after that point lose their thinking blocks (else the request would be rejected); their text
  and tool calls stay. So with Claude, raise `images_low` as well (e.g. `images_max` and `images_low` both to 90).

```bash
HEXASHELL_API=anthropic HEXASHELL_API_BASE=https://<your endpoint>/v1 \
HEXASHELL_API_KEY_FILE=~/.config/hexashell/claude-key \
HEXASHELL_MODEL=claude-opus-5-5 HEXASHELL_REASONING_EFFORT=medium \
HEXASHELL_IMAGES_MAX=90 HEXASHELL_IMAGES_LOW=90 \
bash scripts/run_one.sh push_T 0 0 3
```

Unless marked otherwise, the results above were obtained with `gpt-6-astra`, and those on the real robots with
`claude-opus-5-5`.

For vLLM models that use a chat template, set `HEXASHELL_API_PROTOCOL=chat`. Enable `history_reasoning: true`
if the model was trained with the reasoning from earlier replies in its conversation history.

<a id="robodojo-eval"></a>

## Evaluating on RoboDojo

### Official protocol

RoboDojo's own evaluation runs each task with seeds 0, 1 and 2, 50 episodes per task and seed (`--eval-num native`; for
the twelve Generalization tasks, 25 episodes of the task and 25 of its `_random` variant, which has clutter added). The
agent track scores the 34 tasks of Generalization, Precision, Long-Horizon and Memory; the eight Open tasks are outside
it. `summarize` then reads the records under `eval_result/RoboDojo/` and writes `eval_result/RoboDojo/_summary.md`:
success rate and score (task progress) per task and seed, and per capability dimension. HexaShell runs in it unchanged:

```bash
source config/env.sh && cd "$ROBODOJO_ROOT"
for task in stack_blocks stack_blocks_random; do       # every task, and each Generalization task's _random variant
    for seed in 0 1 2; do
        bash scripts/robodojo.sh eval --policy-dir XPolicyLab/policy/HexaShell --task "$task" \
            --ckpt no-checkpoint --policy-env "$POLICY_ENV" --eval-env "$EVAL_ENV" --env-cfg arx_x5 \
            --action-type joint --seed "$seed" --eval-num native --policy-gpu 0 --env-gpu 0
    done
done
bash scripts/robodojo.sh summarize
```

`--action-type joint` is required (HexaShell sends joint targets); the checkpoint name is not used. The policy needs
no GPU of its own. `robodojo.sh benchmark` runs all tasks or a selection for a seed, also spread over several GPUs
(`--gpu-ids`; see its `--help`). The full protocol covers 5,100 episodes for 34 tasks. Each episode allows up to 100 model
replies and 90 minutes. On 30 November 2026, HexaShell scored **89.80** with **87.52%** success in the official
[RoboDojo-Agent\* mixed ranking](https://robodojo-benchmark.com/leaderboard#agent).

### Our test under the agent track's rules

Since 14 November 2026 RoboDojo's agent track admits no task-specific input beyond the benchmark's own description and
scoring of each task: no skills, programs or tools written for single tasks, and no checker conditions in the prompt. Our
runs follow these rules. The task card gives the instruction and the official description and scoring
(`obs["extra_info"]["detailed_instruction"]`), not the task's name or dimension, and the system prompt
(`prompts/robodojo/`) leaves out the tolerances of checkers and advice that fits single tasks.

Our test uses 34 tasks × 30 public episodes, or **1,020 episodes**. Each seed (0–2) contributes layouts 10–19.
For Generalization, half the episodes use the standard scene and half use the cluttered variant. The table compares
our runs with selected entries from the 15 December 2026 leaderboard. The last four columns are success rates (%).

| Method | Score | Success rate | Generalization | Precision | Long-Horizon | Memory |
|---|---|---|---|---|---|---|
| HyperBrain-RSI\* | 89.7 | 86.1 | 79.5 | 84.3 | 82.8 | 98.0 |
| HERON-WorldRUA | 85.9 | 82.8 | 73.5 | 79.3 | 80.5 | 98.0 |
| PyRUA-REAL\* | 81.4 | 76.8 | 55.3 | 92.0 | 73.0 | 86.7 |
| GPT-6-Astra agent (RoboDojo team) | 27.6 | 20.4 | 30.5 | 4.0 | 8.3 | 38.7 |
| HexaShell, GPT-6-Astra | 79.0 | 74.0 | 66.4 | 67.1 | 64.2 | 98.3 |
| HexaShell, GPT-6.2-Astra | 87.6 | 84.8 | 80.3 | 82.9 | 82.1 | 93.9 |
| **HexaShell, GPT-6.3-Astra** | **94.6** | **93.2** | **88.6** | **92.5** | **92.1** | **99.4** |

<sub>\* Only included in RoboDojo's mixed ranking. Leaderboard entries use hidden layouts. The three HexaShell rows
are our evaluations on public layouts.</sub>

- **How to read the rates.** RoboDojo averages success rates over tasks within each dimension, then over the four
  dimensions. Generalization gives equal weight to standard and cluttered scenes. With GPT-6.3-Astra this gives
  **93.2%**, with 941 successes in 1,020 episodes (92.3% by episode).
- **Paired results.** GPT-6-Astra solved 731 episodes and GPT-6.2-Astra solved 854. The GPT-6.3-Astra run solved
  122 episodes that GPT-6.2-Astra missed and missed 35 that it solved. The GPT-6.3-Astra run also used a newer
  harness and prompt.

<a id="robodojo-skills"></a>

### Earlier runs, without and with skills

Two runs with GPT-6-Astra at `xhigh`, made before the agent track's rules, differ only in the skills. Their task card also
named the task and its dimension and gave the description and scoring from RoboDojo's wiki, and their prompt was the one
before the changes above; neither this prompt nor the skills are in this repository. The same 1,020 episodes, and the eight
Open tasks, which have no skills:

| Dimension | Tasks | Without skills | With skills |
|---|---|---|---|
| Generalization | 12 | 232/360 (64.4%) | **280/360 (77.8%)** |
| Precision | 8 | 126/240 (52.5%) | **207/240 (86.3%)** |
| Long-Horizon | 8 | 131/240 (54.6%) | **199/240 (82.9%)** |
| Memory | 6 | 178/180 (98.9%) | 178/180 (98.9%) |
| All four | 34 | 667/1020 (65.4%) | **864/1020 (84.7%)** |
| Success rate (mean of the four dimensions) | | 67.6 | **86.5** |
| Open | 8 | 190/240 (79.2%) | 190/240 (79.2%): no skills, the same episodes |
| Success rate, with Open (mean of the five dimensions) | | 69.9 | **85.0** |
| Score, with Open (mean of the five dimensions) | | 75.7 | **88.8** |

- **What the skills do**, episode by episode on the 1,020 episodes: 234 succeeded only with skills, 37 only without
  (667 → 864). At effort `high` the same skills went from 615 to 783 (+228/−60).
- **Reasoning effort**: without skills, `xhigh` scored 667 against 615 at `high` (+120/−68, exact sign test p < 0.001);
  with skills, 844 against 782 on the 990 episodes of 33 tasks (+116/−54, p < 0.001). The picture window, without skills
  at `high`: 818 at 90/60 against 805 at 20/14 on the same 1,140 episodes (p = 0.40).

<details>
<summary>Per task (successes out of 30)</summary>

| Dimension | Task | Agent track, GPT-6-Astra | Agent track, GPT-6.2-Astra | Earlier, without skills | Earlier, with skills |
|---|---|---|---|---|---|
| Generalization | arrange_largest_number | 28 | 29 | 26 | 26 |
| Generalization | fold_clothes | 23 | 13 | 22 | 23 |
| Generalization | hang_mugs | 8 | 14 | 2 | 7 |
| Generalization | make_toast | 16 | 29 | 15 | 21 |
| Generalization | pack_objects_into_box | 8 | 15 | 8 | 26 |
| Generalization | pour_liquid_into_cup | 24 | 24 (of 29) | 17 | 29 |
| Generalization | push_T | 30 | 30 | 30 | 30 |
| Generalization | sort_nesting_dolls_by_size | 27 | 29 | 25 | 29 |
| Generalization | stack_blocks | 30 | 30 | 30 | 30 |
| Generalization | stack_bowls | 29 | 29 | 30 | 30 |
| Generalization | store_laptop_and_headphones | 0 | 0 | 0 | 1 |
| Generalization | sweep_blocks | 16 | 27 | 27 | 28 |
| Precision | build_tower | 25 | 29 | 14 | 29 |
| Precision | deposit_coin | 15 | 21 | 13 | 13 |
| Precision | fasten_screws | 28 | 30 | 10 | 30 |
| Precision | insert_key | 0 | 1 | 0 | 20 |
| Precision | insert_tubes | 28 | 30 | 24 | 29 |
| Precision | play_Xylophone | 30 | 30 | 28 | 30 |
| Precision | plug_in_charger | 10 | 27 | 9 | 28 |
| Precision | pour_balls_into_vase | 25 | 30 | 28 | 28 |
| Long-Horizon | classify_objects | 30 | 30 | 30 | 29 |
| Long-Horizon | fill_egg_holder | 3 | 14 | 4 | 19 |
| Long-Horizon | fill_pen_holder | 8 | 29 | 2 | 16 |
| Long-Horizon | make_kong | 10 | 21 | 0 | 30 |
| Long-Horizon | organize_table | 14 | 29 | 10 | 16 |
| Long-Horizon | play_stacking_toy | 30 | 29 | 26 | 30 |
| Long-Horizon | play_tic_tac_toe | 30 | 30 | 29 | 30 |
| Long-Horizon | put_bottles_into_dustbin | 29 | 29 | 30 | 29 |
| Memory | cover_blocks | 30 | 30 | 30 | 30 |
| Memory | imitate_sorting_sequence | 30 | 30 | 29 | 30 |
| Memory | match_and_pick_from_conveyor | 30 | 30 | 30 | 30 |
| Memory | press_by_number | 27 | 29 | 29 | 30 |
| Memory | swap_T | 30 | 30 | 30 | 30 |
| Memory | swap_blocks | 30 | 30 | 30 | 28 |
| Open | align_blocks | – | – | 29 | – (no skill) |
| Open | classify_objects_by_language | – | – | 28 | – (no skill) |
| Open | general_pickup | – | – | 29 | – (no skill) |
| Open | pick_from_conveyor_by_image | – | – | 20 | – (no skill) |
| Open | pour_by_language | – | – | 28 | – (no skill) |
| Open | solve_equation | – | – | 27 | – (no skill) |
| Open | stack_blocks_by_language | – | – | 29 | – (no skill) |
| Open | store_tools_in_toolbox | – | – | 0 | – (no skill) |

</details>

### Single runs and batches

These use the layout patch above.

```bash
source config/env.sh
bash scripts/run_one.sh stack_blocks 0 1 3       # task, seed, layout, simulator GPU [, episodes, run name]
mkdir -p logs && printf 'stack_blocks 0 1\nswap_T 0 2\n' > logs/demo.todo
GPUS=1,2,3 bash scripts/batch.sh demo 2          # "task seed layout" per line; at most 2 at once
python eval/report.py results/demo               # success, progress, turns, time, tokens per task
```

`batch.sh` starts episodes where there is free GPU memory, also beside other users' jobs, lists again those that
never started or that the model gateway cut short, and replaces a layout RoboDojo discards as unstable by another one. Its
header lists the other settings.

<a id="robocoliseum-eval"></a>

## Evaluating on RoboColiseum

In [RoboColiseum](https://robocoliseum.ai) the benchmark is the client: Genie Sim asks the agent for action rows over a
websocket, locally or on the competition's platform, and HexaShell answers. Besides the shared calls the robot API has
those of the robot it meets: `waist`, `head` and `body` for the torso of the AgiBot robots, `drive` for the base, `hand`
for the Wuji hands. Local episodes are split into learning, validation and test parts by instance, and a run opens a
validation or test instance only when the part is named (`--part`). Skills are on with `HEXASHELL_SKILLS=1`. Season I is in
[docs/more_results.md](docs/more_results.md#robocoliseum1).

**Season II** (Genie Sim 3.6): 50 scored tasks on four boards, `finemanip` (8 tasks, AgiBot G2), `wbc` (8, G2 driving its
base), `crsemb` (24 on four robots: AgiBot G2, AgiBot G1, ARX and AgileX) and `dexmanip` (10, G2 with two Wuji hands), in
Isaac Sim (45 tasks), libuipc (3), Newton (1) and MuJoCo (1).

```bash
source config/env.sh
# local, with the Genie Sim 3.6 image
HEXASHELL_SKILLS=1 $HEXASHELL_PYTHON -m hexashell.benches.robocoliseum.run \
    --config g2op_crsemb_hang_cups_on_cup_tree --instance 0
# online: one job plays all four boards
$HEXASHELL_PYTHON -m hexashell.benches.robocoliseum.challenge login
$HEXASHELL_PYTHON -m hexashell.benches.robocoliseum.challenge submit --name <name>    # --yes sends it
export HEXASHELL_MODEL=gpt-6.2-astra HEXASHELL_REASONING_EFFORT=xhigh                 # the model of our official entry with skills
bash hexashell/benches/robocoliseum/online.sh 4 results/online_season2
```

### Local test without skills

With GPT-6.3-Astra at `xhigh` and task skills disabled, HexaShell succeeded in **130 of 296 local test episodes (43.92%)**.
We evaluated 48 of the 50 configurations. The simulator could not start two whole-body control tasks.
The [per-task tables](docs/robocoliseum_s2_gpt63_no_skills.md) and [CSV](docs/robocoliseum_s2_gpt63_no_skills.csv)
give the success count, success rate and mean score for each task and robot, including all 24 cross-embodiment configurations.

### Official evaluation with skills

HexaShell placed **first overall** on the [Season II leaderboard](https://robocoliseum.ai/robocoliseum/leaderboard?season=season2&model_type=all) in the paper's December 17, 2026 snapshot.
The organizers evaluated **1,200 episodes** across 50 configurations. The table shows the top five entries on a 0–100 scale.
The overall score is the mean of the four board scores.

| Method | Overall | Fine manipulation | Cross-embodiment | Whole-body control | Dexterous manipulation |
|---|---:|---:|---:|---:|---:|
| **HexaShell**, GPT-6.2-Astra with skills | **54.08** | **68.11** | **55.38** | 47.00 | 45.84 |
| Auriga | 42.31 | 60.67 | 37.06 | **51.46** | 20.07 |
| FF Omnimind | 27.46 | 32.05 | 14.34 | 24.61 | 38.86 |
| GPT-6.2-Astra (organizers' baseline) | 27.37 | 40.68 | 21.74 | 31.01 | 16.07 |
| Gemini 4 Neon (organizers' baseline) | 24.43 | 48.30 | 27.23 | 14.21 | 7.98 |

The [paper](https://arxiv.org/pdf/2610.23479) rounds scores to one decimal place (54.1 overall). HexaShell used
GPT-6.2-Astra at `xhigh`, SAM 3 and task skills. The simulator sends the task instructions, stage descriptions,
images and robot readings, with depth and calibration when available. See the
[adapter](hexashell/benches/robocoliseum/), [prompts](prompts/robocoliseum/), [skills](skills/robocoliseum/)
and [notes on skill selection](skills/README.md).

`python -m hexashell.benches.robocoliseum.batch` plans, runs and reports local batches over several machines, and
`challenge` also shows the account, the quota, the jobs, their scores, a failed job's log and the public ranking. Both
modules say in their headers how to use them. Use your own account and your own model key.

<a id="robocasa-eval"></a>

## Evaluating on RoboCasa365

The port plays RoboCasa's kitchens, tasks and success checks unchanged, through robosuite's controllers: a PandaOmron
robot in the 50 target tasks (18 atomic, 16 composite seen, 16 composite unseen), three RGB cameras (left, right,
wrist) at 512 × 512. `robot.drive` moves the base. The agent gets no depth camera: depth is estimated from the left
and right pictures (stereo, `hexashell/vision/stereo.py`) and carried into the wrist camera's view, and the robot's
own pixels are drawn from its joint readings and its model. The [paper's main result](#casa-pretrain50) uses stereo
depth. The [earlier skill comparison](#casa-earlier) uses depth images from the simulator.

### Official protocol

- **Split** `pretrain`: kitchen layouts and styles 11–60 with the pretraining objects; the seed draws the kitchen
  (RoboCasa draws again when a task cannot be built in it), the objects and their placement.
- **Episodes**: 50 per task, seeds 1000–1049.
- **Success**: RoboCasa's `_check_success()`, at every step; the episode ends at the first success.
- **Horizon**: each task's official horizon in 20 Hz control steps; besides, at most 60 replies of the model for an
  atomic task and 100 for a composite one, and two hours.
- **Score**: the success rate of each group (atomic seen, composite seen, composite unseen) and their weighted mean,
  18/16/16 over 50.

```bash
source config/env.sh                         # with HEXASHELL_ROBOCASA_SPLIT=pretrain, as in the template
# one episode
$HEXASHELL_PYTHON -m hexashell.benches.run --bench robocasa --task CloseFridge --seed 1000 --split pretrain \
    --out results/demo
# the full protocol: 2500 episodes on warm simulator servers, two on GPU 0 and two on GPU 1, at most 4 at once
mkdir -p logs && $HEXASHELL_PYTHON -c 'from hexashell.benches.robocasa.protocol import TASKS
for tasks in TASKS.values():
    for task, _ in tasks:
        for seed in range(1000, 1050): print("robocasa", task, seed)' > logs/casa_official.todo
HEXASHELL_ROBOCASA_SPLIT=pretrain python3 scripts/bench_pool.py casa_official 0,0,1,1 4
python3 scripts/bench_score.py results/casa_official     # group rates and the weighted score
```

Our RoboCasa365 skills are not in this repository. Skills of your own in `skills/robocasa/<Task>.md` go into the task
card with `--set skills=yes` (`SETS="skills=yes"` for a batch).

`scripts/bench_pool.py` keeps the list in `logs/NAME.todo` (lines can be added or removed while it runs), plays
episodes one after another on warm simulator servers, plays again an episode that ended in an error, and lists again
one the model gateway cut short, holding new starts for a while. `python3 scripts/pool_status.py . NAME` shows how a
batch is doing; `scripts/gateway_guard.sh . NAME` pauses it while the gateway does not answer.
`scripts/bench_batch.sh` works through the same list with a fresh simulator per episode. A server starts only on a
GPU with 3 GB free (`NEED`).

#### Comparing RoboCasa365 runs

[![HexaShell on the RoboCasa365 agentic leaderboard, 77.1% success](https://img.shields.io/badge/RoboCasa365%20%C2%B7%20agentic-77.1%25-17745B)](https://physicalysis.com/rankings/agents/kitchens#chart "View the results on Physicalysis")

The [agentic leaderboard](https://robocasa.ai/leaderboard.html) lists HexaShell with GPT-6.2-Astra at **77.1%** (31 Dec 2026).
The paper’s **79.2%** uses [50 fixed kitchens](#casa-pretrain50). Check the split and seeds before comparing runs.

| Run | Split | Seeds | Episodes |
|---|---|---|---:|
| Official protocol | `pretrain` | 1000–1049 | 2,500 |
| Paper, stereo without skills | `pretrain50` | 20–39 | 1,000 |

Pass the directories as separate arguments. The scorer treats paths joined with `+` as one run and rejects mixed splits.

```bash
python3 scripts/bench_score.py --per-task results/casa_official results/casa_pretrain50
```

<a id="casa-pretrain50"></a>

### Other split: pretrain50

The default split when none is given (`--split`, `$HEXASHELL_ROBOCASA_SPLIT`): 50 fixed kitchens of the pretraining
set, seed `s` in kitchen `s % 50`; seeds 0–9 for learning, 10–19 for validation, 20–49 for testing. Our RoboCasa365
skills (not in this repository) were written on seeds 0–9 and checked on 10–19. Its kitchens are among those the
official split draws from.

#### Stereo depth, without skills

With GPT-6.2-Astra, HexaShell completed **792 of 1,000 episodes (79.2%)** across the 50 tasks. We ran seeds 20–29
and 30–39 with up to 60 replies for atomic tasks, 100 for composite tasks and 120 minutes per episode. Both runs used
stereo depth. For masking the robot's pixels, the first used the renderer's segmentation and the second used the
robot model and joint readings.

| Task group | Successes | Success rate |
|---|---:|---:|
| Atomic (18 tasks) | 304/360 | 84.4% |
| Composite seen (16) | 229/320 | 71.6% |
| Composite unseen (16) | 259/320 | 80.9% |
| **Overall** | **792/1,000** | **79.2%** |

<a id="casa-earlier"></a>

#### Earlier skill comparison with simulator depth

We ran GPT-6-Astra at `xhigh` on seeds 20–49, with and without skills (1,500 episodes each).
This earlier harness used the simulator's depth camera and allowed 40 replies per atomic task.
The model, code, reply limits and image windows also changed between versions, so the difference from the stereo
result cannot be attributed to depth alone.

| Group | Without skills | With skills |
|---|---|---|
| Atomic (18 tasks) | 354/540 (65.6%) | **492/540 (91.1%)** |
| Composite seen (16) | 243/480 (50.6%) | **408/480 (85.0%)** |
| Composite unseen (16) | 293/480 (61.0%) | **384/480 (80.0%)** |
| Weighted (18/16/16) | 59.3 | **85.6** |

- The skills were learned for all 50 tasks, so the composite "unseen" tasks were not unseen for HexaShell: their
  skills come from our own runs on seeds 0–9.
- **Skills**, episode by episode: 466 episodes succeeded only with skills, 72 only without. The two runs also differ in
  the picture window (20/14 with skills, 50/30 without), so not all of the gap is the skills'. Without skills the weakest
  tasks were WashLettuce 1/30, ScrubCuttingBoard 2/30, LoadDishwasher 3/30, SeparateFreezerRack 3/30 and RinseSinkBasin
  4/30. Of the 610 failures without skills the model ended 393 itself, 215 ran out of steps and 2 out of time; of the 216
  with skills it ended 159 itself, and 57 ran out of steps.
- With skills the weakest tasks were HeatKebabSandwich 10/30, PackIdenticalLunches 13/30, ArrangeTea 16/30,
  SteamInMicrowave 17/30, SeparateFreezerRack 18/30 and MakeIceLemonade 19/30.
<details>
<summary>Per-task successes for both versions</summary>

| Task | Group | GPT-6.2-Astra, stereo, no skills (/20) | GPT-6-Astra, no skills (/30) | GPT-6-Astra, skills (/30) |
|---|---|---:|---:|---:|
| CloseBlenderLid | atomic | 15 | 15 | 21 |
| CloseFridge | atomic | 19 | 20 | 26 |
| CloseToasterOvenDoor | atomic | 17 | 6 | 28 |
| CoffeeSetupMug | atomic | 17 | 15 | 26 |
| NavigateKitchen | atomic | 19 | 25 | 26 |
| OpenCabinet | atomic | 20 | 14 | 27 |
| OpenDrawer | atomic | 17 | 22 | 29 |
| OpenStandMixerHead | atomic | 13 | 14 | 28 |
| PickPlaceCounterToCabinet | atomic | 18 | 23 | 26 |
| PickPlaceCounterToStove | atomic | 20 | 29 | 28 |
| PickPlaceDrawerToCounter | atomic | 18 | 24 | 28 |
| PickPlaceSinkToCounter | atomic | 20 | 28 | 27 |
| PickPlaceToasterToCounter | atomic | 16 | 25 | 27 |
| SlideDishwasherRack | atomic | 18 | 24 | 28 |
| TurnOffStove | atomic | 16 | 27 | 28 |
| TurnOnElectricKettle | atomic | 20 | 28 | 30 |
| TurnOnMicrowave | atomic | 13 | 8 | 29 |
| TurnOnSinkFaucet | atomic | 8 | 7 | 30 |
| DeliverStraw | composite seen | 18 | 23 | 28 |
| GetToastedBread | composite seen | 17 | 25 | 25 |
| KettleBoiling | composite seen | 20 | 29 | 28 |
| LoadDishwasher | composite seen | 15 | 3 | 27 |
| PackIdenticalLunches | composite seen | 4 | 9 | 13 |
| PreSoakPan | composite seen | 14 | 6 | 30 |
| PrepareCoffee | composite seen | 19 | 21 | 24 |
| RinseSinkBasin | composite seen | 7 | 4 | 26 |
| ScrubCuttingBoard | composite seen | 9 | 2 | 30 |
| SearingMeat | composite seen | 15 | 20 | 28 |
| SetUpCuttingStation | composite seen | 17 | 21 | 25 |
| StackBowlsCabinet | composite seen | 20 | 29 | 28 |
| SteamInMicrowave | composite seen | 12 | 10 | 17 |
| StirVegetables | composite seen | 17 | 20 | 28 |
| StoreLeftoversInBowl | composite seen | 14 | 20 | 25 |
| WashLettuce | composite seen | 11 | 1 | 26 |
| ArrangeBreadBasket | composite unseen | 19 | 25 | 23 |
| ArrangeTea | composite unseen | 18 | 18 | 16 |
| BreadSelection | composite unseen | 19 | 23 | 28 |
| CategorizeCondiments | composite unseen | 18 | 24 | 26 |
| CuttingToolSelection | composite unseen | 17 | 15 | 30 |
| GarnishPancake | composite unseen | 19 | 14 | 27 |
| GatherTableware | composite unseen | 8 | 10 | 23 |
| HeatKebabSandwich | composite unseen | 11 | 6 | 10 |
| MakeIceLemonade | composite unseen | 13 | 19 | 19 |
| PanTransfer | composite unseen | 20 | 24 | 25 |
| PortionHotDogs | composite unseen | 19 | 27 | 27 |
| RecycleBottlesByType | composite unseen | 20 | 30 | 30 |
| SeparateFreezerRack | composite unseen | 11 | 3 | 18 |
| WaffleReheat | composite unseen | 17 | 22 | 25 |
| WashFruitColander | composite unseen | 15 | 9 | 30 |
| WeighIngredients | composite unseen | 15 | 24 | 27 |

</details>

<a id="simple-eval"></a>

## Evaluating on SIMPLE (Unitree G1)

[SIMPLE](https://github.com/physical-superintelligence-lab/SIMPLE) ([paper](https://arxiv.org/abs/2606.08278)) is a
loco-manipulation benchmark for a Unitree G1 with three-finger hands: MuJoCo dynamics, rendered by Isaac Sim, with a
learned whole-body controller below the arms. We play its five public tasks (the code of XMoveBendPick is not public).
`walk`, `body`, `hand`, `fingers` and `gaze` take the place of `goto` and `gripper` in the robot API; the calls for seeing
and measuring are the shared ones.

```bash
source config/env.sh
$HEXASHELL_PYTHON -m hexashell.benches.run --bench simple --task bend_pick --seed 1001 --egl 0 --set skills=yes \
    --out results/simple_dev
```

The tasks are `bend_pick`, `tabletop_grasp`, `xmove_pick`, `locomotion_pick_between_tables` and `handover`. Seeds
1000–1999 draw learning layouts and 2000–2999 validation layouts; 3000–3029 are the 30 official evaluation episodes, which
open only with `HEXASHELL_SIMPLE_OFFICIAL_TEST=1` (and `SIMPLE_EVAL_DIR`). An episode runs to the first success or 45 s
(2,250 steps), with at most 60 replies; a success within the official step limit is also counted. The 150 official test
episodes, with skills:

| Task | Official limit (steps) | Within the official limit | Within 45 s |
|---|---|---|---|
| XMovePick | 800 | 30/30 | 30/30 |
| TabletopGrasp | 800 | 30/30 | 30/30 |
| BendPick | 400 | 23/30 | 23/30 |
| Handover | 800 | 22/30 | 29/30 |
| LocomotionPickBetweenTables | 1,200 | 26/30 | 30/30 |
| **Total** | | **131/150 (87.3%)** | **142/150 (94.7%)** |

- **How the setting differs from SIMPLE's own.** The agent sees through a movable RGB-D camera at the position of
  SIMPLE's fixed head camera and is given the robot's own state; the pose of the pelvis comes from the simulator, an
  odometry without drift. Thinking and looking cost no simulated time, so episodes are counted in steps.
- Episodes interrupted by the infrastructure were run again. One of them (BendPick), whose first attempt had already
  missed, counts as a failure.

<a id="dexjoco-eval"></a>

## Evaluating on DexJoCo-X (Wuji hands)

[DexJoCo-X](https://github.com/dexjoco-x/DexJoCo-X-public) has six tasks for one or two Franka Panda arms with dexterous
hands, in MuJoCo; we play it with the Wuji hand, five fingers with four joints each. An episode is the official one: the
official camera profile, the bounds of one step and the step limit of each task (1,000–2,000 steps at 20 Hz), besides at
most 50 replies. `hand`, `fingers` and `arc` take the place of `goto` and `gripper`.

```bash
source config/env.sh
$HEXASHELL_PYTHON -m hexashell.benches.run --bench dexjoco_x --task hammer_nail --seed 101165 --egl 0 \
    --out results/dexjoco_x_dev
```

Learning and validation use the scenes of the official training data (ten seeds each per task); the official evaluation's
seeds open only with `HEXASHELL_DEXJOCO_X_OFFICIAL_TEST=1`. Our test runs the first 50 of the 150 official seeds of each
task:

| Task | Without skills | With skills |
|---|---|---|
| bimanual_microwave_cook | 41/50 | 48/50 |
| bimanual_photograph | 47/50 | 50/50 |
| bimanual_unlock_ipad | 50/50 | 50/50 |
| hammer_nail | 49/50 | 49/50 |
| pick_bucket | 50/50 | 50/50 |
| single_hand_hanoi | 49/50 | 50/50 |
| **Total** | **286/300 (95.3%)** | **297/300 (99.0%)** |

- With skills 13 episodes are gained and 2 lost. Only bimanual_microwave_cook and bimanual_photograph had skills in this
  test, so the other four tasks were run twice in the same setting; hammer_nail's skill was written afterwards and checked
  on validation seeds only.
- The task card states what each environment checks (the conditions and tolerances of its success and failure), since the
  instructions alone leave them open. The agent gets proprioception and the RGB-D cameras, and no contact information from
  the simulator.

<a id="mind2act-eval"></a>

## Evaluating on Mind2Act World

[Mind2Act World](https://github.com/Mind2Act/Mind2Act_World) has 30 tasks for two ARX X5 arms in Isaac Sim 5.1, in three
suites of ten (Mind, Act and Mind2Act), each at three difficulties: 90 cells. The agent sees the head camera and the two
wrist cameras (RGB, 640×480, no depth). The official evaluation runs on layouts that are not public and without skills;
HexaShell's Harbor agent below runs without them. For our own evaluation, skills for 23 of the tasks are in
[`skills/mind2act/`](skills/README.md), learned on the training layouts (`--part learn`) and checked on the validation
layouts (`--part validation`).

Set it up as the release's quick start describes: Isaac Sim 5.1's Python, the `release-v1.0.1` development assets
unpacked (the folder then holds `train/` and `validation/`), and the release installed from its `main` branch (we use
9159b6f). Then, from the checkout's root:

```bash
source config/env.sh                       # HEXASHELL_PYTHON and the model's settings
export ISAAC_PYTHON=<Isaac Sim 5.1 Python with the release installed>
export MIND2ACT_ASSET_ROOT=<the unpacked development assets> MIND2ACT_ROOT=<a folder for the batches>
echo '{"mode": "link"}' > mind2act_link.json
env -u DISPLAY -u XAUTHORITY $ISAAC_PYTHON -m hexashell.benches.mind2act.launch \
    --batch dev --gpus 0 --adapter-config mind2act_link.json --part learn --task CP06 --difficulty easy
```

Every layout runs on the official runner (`run_attempt`: a fresh Isaac worker per layout, with the official wall clock,
sealing and scoring) and under the official agent budget of its task and difficulty (`coding-agent-e2e-x4-v1`): four
times the cell's end-to-end physics ticks, 150 decisions and 21,600 s. One reply of the model is one decision, and
physics stands still while the model thinks. `--part learn` and `--part validation` take the layouts of
[cases.json](hexashell/benches/mind2act/cases.json): four of the 20 train and two of the 10 validation layouts of every
cell (360 and 180); `--case` names single layouts. Records go to `$MIND2ACT_ROOT/runs/<batch>/`.

- **How the setting differs from the official evaluation.** HexaShell's interface (one Python cell per reply and the
  robot API) takes the place of the official agent and its four tools. The model is given the official goal and TASK
  RECIPE of the cell, the camera models, and the two arm bases and the table height measured from the layout's station,
  as the official deployment gives its agent. Our launcher runs several layouts per batch and admits a GPU by its free
  memory; a layout whose spec names no cameras is run with the three cameras of the release's other specs.

**Our evaluation with skills.** GPT-6-Astra at `high` with skills, on the validation layouts:

```bash
env -u DISPLAY -u XAUTHORITY $ISAAC_PYTHON -m hexashell.benches.mind2act.launch \
    --batch val --gpus 0 --adapter-config mind2act_link.json --part validation \
    --episode-set model=gpt-6-astra --episode-set reasoning_effort=high --episode-set skills=true
```

Of the 180 layouts, CP07's six are left out: the release runs CP07's validation layouts only in its end-to-end mode,
not through an agent adapter. Two layouts whose Isaac worker did not start in time were run again. All layouts have
clean backgrounds, since the development assets hold no randomized ones. A layout counts as a success when the
100-point condition of its task is met: 116 of 174 (66.7%).

| Suite | Easy | Medium | Hard | All |
|---|---|---|---|---|
| Mind | 19/20 | 19/20 | 19/20 | 57/60 (95.0) |
| Act | 14/20 | 12/20 | 12/20 | 38/60 (63.3) |
| Mind2Act, without CP07 | 9/18 | 8/18 | 4/18 | 21/54 (38.9) |
| All | 42/58 | 39/58 | 35/58 | **116/174 (66.7)** |

In Mind2Act's Harbor setup (the public `m2a-device/1.0` HTTP service), HexaShell runs as a Harbor agent; building and
running it are described in [integrations/mind2act_harbor/README.md](integrations/mind2act_harbor/README.md).

<a id="robotwin-eval"></a>
<a id="liberopro2-eval"></a>
<a id="liberopro-eval"></a>

## More benchmarks

RoboColiseum Season I, RoboTwin 2.0, LIBERO-Pro 2.0 and LIBERO-PRO: how to run them, their protocols and our results are in
[docs/more_results.md](docs/more_results.md).

<a id="real-robots"></a>

## Real robots

On real robots the loop, the sandbox, the API and the camera geometry are those of the simulated benchmarks. An adapter
talks to the robot's own service over HTTP, and the service plans, checks and executes every motion.

<p align="center"><img src="assets/real-robots.jpg" alt="HexaShell on two PiPER-X arms and on a Franka FR3" width="960"></p>

<p align="center"><sub><b>HexaShell on real robots</b>, time from left to right. Top: two PiPER-X arms push the T into its
target pose. Bottom: a Franka FR3 pours the objects out of a bowl.</sub></p>

Ten episodes of each of 14 tasks with Claude Opus 5.5, without skills (117 of 140 succeed):

| Two PiPER-X arms | Successes | Franka FR3, single arm | Successes |
|---|---|---|---|
| Shuffle blocks | 10/10 | Put lemon on plate | 10/10 |
| Sort blocks by language instruction | 10/10 | Take lemon off plate | 10/10 |
| Stack blocks | 9/10 | Lay bottle down | 7/10 |
| Unstack blocks | 8/10 | Stand bottle up | 4/10 |
| Cover blocks | 10/10 | Pour objects out of bowl | 10/10 (3 at the first attempt) |
| Sort pens and plush toys | 7/10 | **Total** | **41/50** |
| Put papaya on plate | 9/10 | | |
| Take papaya off plate | 5/10 | | |
| Push T | 8/10 | | |
| **Total** | **76/90** | | |

A real robot has no checker. On the PiPER-X a second model, GPT-6-Astra, supervised each episode and gave a verdict from
fresh pictures and arm feedback; the counts are these verdicts, not a review of every episode by hand, prompts and
supervision rules changed between episodes, and the supervisor is not part of this repository. On the FR3 a person judged
each episode; pouring succeeded three times at the first attempt and seven times after the agent resumed. With the URAI
adapter of this repository, five PiPER-X tasks (shuffle, sort by instruction, stack, unstack, pens and toys) reached 44 of
50. The two papaya tasks ran on a second PiPER-X robot with its own adapter, which is not included; cover blocks ran on a
third one, and push T was reported by a team member without records of each episode. The paper's appendix also logs the
harness's daily use on eleven robots since 27 October 2026.

<a id="real-robot-urai"></a>

### Two PiPER-X arms, through URAI

`hexashell/real/urai` runs HexaShell on two PiPER-X arms with a head camera and two wrist cameras, all RGB-D, managed by
[URAI](https://github.com/HexaFuture/URAI) ([paper](https://arxiv.org/abs/2609.39018)): on the real robot, or on URAI's own
kinematic simulator. The adapter talks to URAI only over its HTTP interface and does not import it; URAI plans and executes
every motion (inverse kinematics, collision checking, time scaling and execution). Besides URAI's draft, preview, execute
and state routes it uses two routes for HexaShell, `GET /api/harness/model` and `POST /api/harness/observe`, the motion
primitives `goto`, `home`, `gripper` and `wait`, and `completion: "hold"`. Our robots run a version of URAI with these
additions; the public URAI does not have them yet (cfc8a13, checked on 2026-11-25) and answers the two routes with 404.
[Section 11.3 of the guide](docs/adding_benchmarks_and_robots.md#113-a-new-robot-a-service-that-speaks-urais-interface)
lists the requests and replies, and the [FR3 service](#real-robot-fr3) of this repository answers them. URAI itself is not
part of this repository.

1. Start URAI's service (a version with these additions), installed in its own environment as
   [its README](https://github.com/HexaFuture/URAI) describes:
   - its simulator: `urai-robot --sim --host 127.0.0.1 --port 7860`;
   - the real robot: `urai-robot --calibration calib.json --rig rig.json --allow-motion --port 7860`. Without
     `--allow-motion` it is read-only: it plans, and refuses motions. On an address other than loopback it needs a
     token, which this side passes in `URAI_TOKEN`.
2. Run an episode here (the policy environment is enough; URAI need not be installed):

```bash
python -m hexashell.real.urai --url http://127.0.0.1:7860 \
  --task 'Move the red block to (0.20, -0.02).' --name move_block --results runs
```

- `--url` or `URAI_URL` is required. `--script cells.py` runs cells split by `# %%` instead of the model;
  `--config settings.json` gives the settings (the names of deploy.yml; `HEXASHELL_<NAME>` still overrides them);
  `--step-limit` is the motion budget, checked before the next call; `--speed` is the speed of `goto` and `home`
  (m/s, default 0.12).
- `goto` also moves in the hand's own axes (`hand_by`, `hand_turn`), and `robot.both(left=..., right=...)` moves both arms
  at once.
- There is no segmentation service on the real robot yet, so `find`, `measure` and `things` are absent and `sam3_url`
  is not used. The model reads pixels off the pictures (`look`, `image`, with a grid or an enlarged crop) and turns
  them into points with `to_world`: from the measured depth first, then a plane at a height it gives, then a second
  view; it checks a point by projecting it back with `to_pixel`. The robot's own pixels come from URAI's collision
  capsules, projected into each picture.
- The six parts of the prompt (`prompts/urai/`), the task card, the API help and all messages are in English, and the
  model is asked to write in English; give tasks and scripts in English.
- `finish` has one more status, `done`; `result.json`'s `success` is null, and the model's report is stored as
  `agent_report`; a person judges the result.
- Records go to `<results>/urai-<name>-<time>/`; `states.jsonl` holds URAI's measured state and the outcome after each
  execution.
- Tests: `tests/test_real_urai.py` needs no URAI; `tests/test_real_urai_sim.py` runs against URAI's simulator service
  (it needs urai with these additions, scipy, fastapi and uvicorn in the environment, and is skipped without them).

<a id="real-robot-fr3"></a>

### Franka FR3

`hexashell/real/franka` holds both sides for a single-arm FR3 with an external and a wrist camera, both with depth. A
service on the robot's computer keeps the connection to the arm (franky, libfranka) and the RealSense cameras and answers
the part of URAI's interface that the PiPER-X adapter uses, so an episode runs the same code with one arm. The service plans
with the FR3's kinematics: inverse kinematics, straight lines and joint swings, checked against the table and against the arm
itself with capsules round the links. After a collision reflex it stops until an operator recovers the arm.

```bash
# on the robot's computer; the first one needs neither robot nor cameras
python -m hexashell.real.franka.server --sim --port 7861                          # kinematic simulator
pip install -r requirements.txt -r requirements-franka.txt                        # franky must match the robot's firmware
python -m hexashell.real.franka.server --rig rig.json --port 7861                 # real robot, read-only
python -m hexashell.real.franka.server --rig rig.json --allow-motion --port 7861  # real robot, moving
# an episode
python -m hexashell.real.franka --url http://127.0.0.1:7861 --task 'Put the red block in the bowl.' \
    --name red_block --results runs
```

`rig.json` describes one cell (the robot's address, the measured table height, the tool, the cameras with their serial
numbers and poses); [hexashell/real/franka/rig.py](hexashell/real/franka/rig.py) lists its fields. The service listens on
loopback; on another address it needs a token in `FRANKA_TOKEN`. Try a task on the simulator and in read-only mode before
`--allow-motion`, and keep the robot's stop within reach.

To run HexaShell on another robot, see
[docs/adding_benchmarks_and_robots.md](docs/adding_benchmarks_and_robots.md).

<a id="embodiedswe-eval"></a>

## Evaluating on EmbodiedSWE

HexaShell writes and tests `solution/solve.py` in a Harbor agent container. The official verifier evaluates
submitted snapshots and the final program in isolation across the exported seeds. The 28 tasks include
24 PhysX and 4 Newton tasks. The default development budget is 100 replies and four hours, subject to the
export's time limit. Follow the [Harbor guide](integrations/embodiedswe_harbor/README.md) to prepare the
environment, validate the dataset and run an episode.

## Records

Use `python -m hexashell.board --records 'results/dojo/*'` to browse existing episodes locally.
The [board guide](docs/board.md) covers launching RoboDojo and RoboColiseum Season II, replay and timing analysis.

Each episode writes a folder under `results/` (a batch's under `results/<NAME>/`), named
`<task>_s<seed>_l<layout>-<time>` for RoboDojo, `<task>_s<seed>-<time>` for the benchmarks that `hexashell.benches.run`
plays, and after the configuration and its layout or instance for RoboColiseum:

- `result.json`: verdict, steps, replies, tokens, time (also the time lost to the model gateway) and the settings;
- `prompt.md`: the system prompt and the task card as sent; `transcript.json`: the conversation (after a context
  compaction, the one before it is in `transcript_before_compaction_N.json`);
- `cells.jsonl` and `cells/NNN.py`: every cell's code, output, time, robot calls and steps;
- `events.jsonl`: requests to the model, motions, dropped pictures; `states.jsonl`: the arms after every action;
- `pictures/`: every picture the model was shown; `frames/`: the cameras after each cell that moved the robot.

`python eval/report.py DIR` summarises a folder of records. Use `python3 scripts/bench_score.py DIR [DIR2 ...]`
to compare batches by task. Join shards of the same run with `+`. Pass different RoboCasa splits as separate
arguments. The scorer keeps the latest valid result for each task and seed.

Both batch runners retry simulator failures and missing verdicts up to `ATTEMPTS` total attempts (default 3).
A verdict of `success=false` counts as a completed trial. If a case still has no valid verdict, the scorer
prints the counts for judged cases, lists the cases to rerun and exits with status 1. Rerun those cases
and include the new records to get the final score.

## Layout

| Path | Contents |
|---|---|
| `docs/` | how to adapt HexaShell to a new benchmark or robot: [English](docs/adding_benchmarks_and_robots.md), [简体中文](docs/adding_benchmarks_and_robots_zh.md); RoboColiseum Season I, RoboTwin 2.0, LIBERO-Pro 2.0 and LIBERO-PRO: [English](docs/more_results.md), [简体中文](docs/more_results_zh.md) |
| `hexashell/runtime/` | the episode loop (`episode.py`), model clients (`llm.py`: OpenAI-compatible or Anthropic, streamed), system prompt and task card (`card.py`), the conversation and its picture window, records |
| `hexashell/kernel/` | the sandboxed worker that runs the model's cells |
| `hexashell/robot/` | the `robot` object the cells see (`proxy.py`), its host side, and the results its calls return |
| `hexashell/motion/` | forward kinematics (`chain.py`), IK and paths (`ik.py`), the driver that turns motions into actions one at a time and judges what happened (`driver.py`) |
| `hexashell/vision/` | `find` / `measure`: SAM3 client, multi-view and depth measurement, the robot's own mask, picture overlays |
| `hexashell/xpl/`, `xpolicylab/HexaShell/` | the XPolicyLab adapter and the policy folder linked into RoboDojo (`deploy.yml`, `deploy.py`, `eval.sh`) |
| `hexashell/benches/` | the ports `robocasa`, `libero`, `liberopro2`, `robotwin`, `simple` and `dexjoco_x` (protocol, simulator server, robot host; `run.py` plays one episode), `mind2act` (Mind2Act World on its official runner: launcher, adapter, episode process) and `robocoliseum1`, `robocoliseum` (Seasons I and II: the benchmark's connection, local runs, batches, online agents); `gpucheck.py` tells a GPU that no longer draws |
| `hexashell/real/` | the real robots: `urai/` (two PiPER-X arms through URAI's HTTP interface) and `franka/` (a Franka FR3: the service on its computer and the episode side) |
| `prompts/robodojo/` | RoboDojo's system prompt in six parts: rules, world, API, seeing, acting, checking |
| `prompts/robocasa/`, `libero/`, `liberopro2/`, `robotwin/`, `robocoliseum/`, `robocoliseum1/`, `simple/`, `dexjoco_x/`, `mind2act/`, `urai/`, `franka/` | the other settings' system prompts |
| `prompts/ladders/` | RoboDojo's task descriptions and official scoring tables, from RoboProbe (see NOTICE; off under the agent track's rules) |
| `skills/` | the skills: `liberopro2/` (8), `libero/` (71), `robotwin/` (50), `robocoliseum1/` (12), `robocoliseum/` (81), `simple/` (5), `dexjoco_x/` (3), `mind2act/` (27: 23 tasks, three suites and a common page); see [skills/README.md](skills/README.md) |
| `services/sam3_server.py` | the machine's shared SAM3 service |
| `scripts/` | runs and batches (`run_one.sh`, `batch.sh`, `bench_batch.sh`, `bench_pool.py`, `liberopro2_lists.py`), scoring (`bench_score.py`), the SAM3 service, gateway checks, patches, environment setup (`setup/`) |
| `eval/report.py` | summary of episode records: success, progress, turns, time, tokens, pictures |
| `bench/` | offline tools: the robot mesh points (`build_robot_points.py`), arm-base fits (`fit_bases.py`) |
| `config/` | `env.example.sh` (machine paths), `benches.yml` (agent settings for the other benchmarks) |
| `third_party/` | submodules: RoboCasa and robosuite |
| `tests/` | pytest, no simulator needed |

<a id="citation"></a>

## 📚 Citation

```bibtex
@misc{gao2026hexashelluniversalharnessrobot,
      title={HexaShell: A Universal Harness for Robot Coding Agents in Simulation and the Real World},
      author={Hongcheng Gao and Jianshu Zeng and Alex Zhou and Shijia Ge and Zelin Zheng and Xuan Shangguan and Yazhe Wang and Jay Zhu and Yexing Wan and Xiping Li and Di Wu and Yongli Wang and Lingyu He and Zhiqi Jia and Sihang Wu and Xiao He},
      year={2026},
      eprint={2610.23479},
      archivePrefix={arXiv},
      primaryClass={cs.RO},
      url={https://arxiv.org/abs/2610.23479},
}
```

## License

Apache License 2.0, see [LICENSE](LICENSE). [NOTICE](NOTICE) lists the files, facts and ideas taken from other
projects (RoboDojo, RoboProbe, PyRUA-Lean, HexaShell-Preview, RoboCasa365 and robosuite, LIBERO and LIBERO-PRO,
LIBERO-Pro 2.0, RoboTwin, RPent, RoboColiseum and Genie Sim, SIMPLE, HITCH, DexJoCo-X, Mind2Act World, EmbodiedSWE, URAI,
franka_description, SAM3).

RoboCasa and robosuite are included only as git submodules, with a patch to RoboCasa. No simulator, benchmark asset
(scenes, objects) or model weight is part of this repository; each has its own license.

## ⭐ Star History

<a href="https://star-history.com/#HexaFuture/HexaShell&Date">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://api.star-history.com/svg?repos=HexaFuture/HexaShell&type=Date&theme=dark" />
    <source media="(prefers-color-scheme: light)" srcset="https://api.star-history.com/svg?repos=HexaFuture/HexaShell&type=Date" />
    <img alt="Star History Chart" src="https://api.star-history.com/svg?repos=HexaFuture/HexaShell&type=Date" />
  </picture>
</a>
