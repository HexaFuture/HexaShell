# More results

**English | [简体中文](more_results_zh.md)**

RoboColiseum Season I, RoboTwin 2.0, LIBERO-Pro 2.0 and LIBERO-PRO: how to run them, their protocols and our results. The
other benchmarks and the real robots are in the [README](../README.md#results). Commands run from the root of the
repository; [scripts/setup/README.md](../scripts/setup/README.md) describes the environments.

Success rates (%) with `gpt-6-astra` at reasoning effort `high`, October–November 2026. RoboTwin 2.0, LIBERO-Pro 2.0 and
LIBERO-PRO are our own evaluations; RoboColiseum's platform runs and scores its episodes. Without skills, nothing is written
for any task; with skills, the task's page of guidance is added to the prompt. "Other results": the best entry of the
benchmark's leaderboard or results reported in papers, each on its own episodes and protocol.

| Benchmark | Episodes | Without skills | With skills | Other results |
|---|---|---|---|---|
| [RoboColiseum](https://robocoliseum.ai/robocoliseum/leaderboard?season=season1&model_type=all) Season I (AgiBot G2, Genie Sim 3.5): four boards, run and scored by the platform; overall score × 100 ([details](#robocoliseum1)) | – | – | **#1**, score **98.45** | MXI SimWorld v0 Preview 96.56 (leaderboard) |
| [RoboTwin 2.0](https://robotwin-platform.github.io/leaderboard): 50 tasks × 15 seeds, randomized scenes, unseen instructions ([details](#robotwin)) | 750 | 84.9 | **96.8** | Noe-0-Preview 87.4 (leaderboard); OmniBrain-0 RSI 88.4 (paper) |
| [LIBERO-Pro 2.0](https://racingemperor.github.io/LIBERO-Pro2.0/leaderboard.html): the 339 test instances, test seeds 152–161 ([details](#liberopro2)) | 3,390 | 75.6 | **90.8** | Fi-1-Preview 84.7 (leaderboard) |
| [LIBERO-PRO](https://github.com/Zxy-MLlab/LIBERO-PRO): 156 tasks × 10 initial states ([details](#liberopro)) | 1,560 | 78.3 (validation states 10–19) | **96.7** (test states 20–29) | HarnessPAI 96.5; ASPIRE 96.0 with GPT-6-Astra (papers, each on its own subset) |

- On RoboTwin 2.0 and LIBERO-Pro 2.0 the two columns differ only in the skills and ran on the same episodes; on LIBERO-PRO
  they also differ in the episodes.
- On RoboTwin 2.0 we run the randomized setting, 15 episodes per task, where the official evaluation has 100 per task in
  each of two settings; on LIBERO-Pro 2.0 we run ten of the 30 seeds of the benchmark's example evaluation.
- The leaderboard snapshots are from 25 November 2026 for RoboColiseum Season I, 2 December for RoboTwin 2.0 and
  17 December for LIBERO-Pro 2.0.

<a id="robocoliseum1"></a>

## RoboColiseum Season I

Genie Sim 3.5, AgiBot G2 with omnipicker grippers; four boards, `instruction`, `spatial`, `manip` and `robust`; 12 skills
([skills/robocoliseum1/](../skills/robocoliseum1/)). As in [Season II](../README.md#robocoliseum-eval), the benchmark is the
client and HexaShell answers its requests, locally or on the competition's platform. Local episodes are split into learning,
validation and test parts by layout, and a run opens a validation or test layout only when the part is named (`--part`).
Skills are on with `HEXASHELL_SKILLS=1`.

```bash
source config/env.sh
# local, with Genie Sim 3.5: one layout, all its instructions
HEXASHELL_SKILLS=1 $HEXASHELL_PYTHON -m hexashell.benches.robocoliseum1.run --config g2op_if_pick_block_color --layout 0
# online, without a simulator: submit a job on a board, then K agents for it
$HEXASHELL_PYTHON -m hexashell.benches.robocoliseum1.challenge login
$HEXASHELL_PYTHON -m hexashell.benches.robocoliseum1.challenge submit --board spatial --name <name>    # --yes sends it
bash hexashell/benches/robocoliseum1/online.sh spatial 4 results/online_spatial
```

| [Leaderboard](https://robocoliseum.ai/robocoliseum/leaderboard?season=season1&model_type=all), score × 100, 25 November 2026 | Overall | Instruction | Spatial | Manipulation | Robustness |
|---|---|---|---|---|---|
| **HexaShell** | **98.45** | **99.80** | 99.58 | **94.53** | **99.87** |
| MXI SimWorld v0 Preview | 96.56 | 99.65 | **99.79** | 86.97 | 99.85 |
| FF Omnimind | 94.55 | 98.61 | 98.54 | 82.55 | 98.51 |
| PyRUA-Lean | 82.77 | 99.25 | 97.92 | 48.97 | 84.92 |

HexaShell took the first place on 10 November 2026 with an overall score of 98.45.

`python -m hexashell.benches.robocoliseum1.batch` plans, runs and reports local batches over several machines, and
`challenge` also shows the account, the quota, the jobs, their scores and a failed job's log. Both modules say in their
headers how to use them. Use your own account and your own model key.

<a id="robotwin"></a>

## RoboTwin 2.0

The same runners and scoring as for [RoboCasa365](../README.md#robocasa-eval), with `robotwin` as the first word of each list
line:

```bash
source config/env.sh
$HEXASHELL_PYTHON -m hexashell.benches.run --bench robotwin --task adjust_bottle --seed 100000 --set skills=yes \
    --out results/demo
# the test list: 750 episodes
mkdir -p logs && $HEXASHELL_PYTHON -c 'from hexashell.benches.robotwin.protocol import test_episodes
for task, seed in test_episodes(): print("robotwin", task, seed)' > logs/twin_test.todo
SETS="skills=yes" python3 scripts/bench_pool.py twin_test 0,0,1,1 4
python3 scripts/bench_score.py results/twin_test
```

The test follows RoboTwin's own evaluation of the clean2random setting: the `demo_randomized` scenes, each task's
step limit (400–1700 steps; one step is one `take_action`, the joint targets of both arms of the aloha-agilex robot),
an instruction from the task's unseen description templates, and per task the first seeds from 100000 that
RoboTwin's expert solves, found as RoboTwin's evaluation finds them (`scripts/setup/scan_robotwin_seeds.py`; the
result is `hexashell/benches/robotwin/seeds.json`). We take the first 15 per task: 750 episodes, with at most 40
replies and two hours each. Seeds below 100000 are for development, 10 for learning and 10 for validation per task,
with instructions from the seen templates; the skills use only those wordings. The tasks are the 50 of RPent's
evaluation list (`eval_seeds.json`, see NOTICE). Scenes are built with three fixes to RoboTwin's runtime (see
`hexashell/benches/robotwin/protocol.py`). Perception uses the colour pictures and the camera models only, as on
RoboDojo (`--set depth=true` reads the depth pictures as well). Both test runs used the settings of `config/benches.yml`
with a picture window of 20/14.

- **With skills 726/750 (96.8%), without them 637/750 (84.9%)** on the same episodes: 101 gained, 12 lost. With skills 36
  tasks pass 15/15; in 29 tasks both runs do.
- The 15 tasks whose skills were revised after the validation round scored 205/225 with skills and 142/225 without, the
  other 35 tasks 521/525 and 495/525. Without skills the two tasks that pick up a bottle with each arm
  (pick_diverse_bottles, pick_dual_bottles) fail all 15 episodes and place_dual_shoes fails 14; with skills each of the
  three passes 14.
- Of the 24 failures with skills the model ended 14 itself, 7 ran out of replies and 3 out of steps; of the 113 without,
  52, 6 and 55. An episode took 8.4 replies on average with skills and 12.0 without.
- We did not run clean2clean (`demo_clean`, seen instructions).

<details>
<summary>Per task, with skills (successes out of 15)</summary>

| Task | | Task | | Task | |
|---|---|---|---|---|---|
| adjust_bottle | 15 | open_microwave | 15 | place_object_stand | 15 |
| beat_block_hammer | 15 | pick_diverse_bottles | 14 | place_phone_stand | 14 |
| blocks_ranking_rgb | 15 | pick_dual_bottles | 14 | place_shoe | 15 |
| blocks_ranking_size | 15 | place_a2b_left | 15 | press_stapler | 15 |
| click_alarmclock | 15 | place_a2b_right | 15 | put_bottles_dustbin | 12 |
| click_bell | 15 | place_bread_basket | 14 | put_object_cabinet | 13 |
| dump_bin_bigbin | 14 | place_bread_skillet | 14 | rotate_qrcode | 14 |
| grab_roller | 15 | place_burger_fries | 15 | scan_object | 12 |
| handover_block | 15 | place_can_basket | 15 | shake_bottle | 15 |
| handover_mic | 15 | place_cans_plasticbox | 15 | shake_bottle_horizontally | 15 |
| hanging_mug | 12 | place_container_plate | 15 | stack_blocks_three | 15 |
| lift_pot | 15 | place_dual_shoes | 14 | stack_blocks_two | 15 |
| move_can_pot | 15 | place_empty_cup | 15 | stack_bowls_three | 11 |
| move_pillbottle_pad | 15 | place_fan | 15 | stack_bowls_two | 15 |
| move_playingcard_away | 15 | place_mouse_pad | 15 | stamp_seal | 15 |
| move_stapler_pad | 15 | place_object_basket | 14 | turn_switch | 15 |
| open_laptop | 15 | place_object_scale | 15 |  |  |

</details>

<a id="liberopro2"></a>

## LIBERO-Pro 2.0

[LIBERO-Pro 2.0](https://github.com/LIBERO-Pro-Team/LIBERO-Pro2.0) ([paper](https://arxiv.org/abs/2610.24587)) perturbs
LIBERO's tasks one way at a time: 22 static perturbations, in place from the start, and 20 dynamic ones, events during
the episode, in six categories. Its test split holds 339 instances of eight tasks, two per suite. Every instance starts
from initial state 0, and the seed sets the draws of the perturbation. Of the 30 seeds of the benchmark's example
evaluation (142–171) we use 142–146 for learning, 147–151 for validation and 152–171 for the test. The reported test is
the first ten, 152–161: 3,390 episodes.

The adapter follows the official evaluation: the same reset, the official actions of relative hand pose and gripper through
the benchmark's own step function, its step limits (220, 280, 300 and 520 steps at 20 Hz for Spatial, Object, Goal and
LIBERO-10) and its success check after every step; besides, at most 40 replies and two hours. The agent sees the front and
the wrist camera, RGB pictures of 512 pixels without depth, and the observation's readings. Its camera models are the
nominal ones, which camera perturbations make wrong. It is not told which perturbation is active: the task card names the
suite, and the current instruction comes with every reply.

```bash
source config/env.sh
$HEXASHELL_PYTHON -m hexashell.benches.run --bench liberopro2 --task libero_goal_t3_S15 --seed 142 --set skills=yes \
    --out results/demo
mkdir -p logs && python3 scripts/liberopro2_lists.py test --seeds 152-161 > logs/libero2_test.todo   # 3390 episodes
SETS="skills=yes" python3 scripts/bench_pool.py libero2_test 0,0,1,1 4
python3 scripts/bench_score.py results/libero2_test      # the leaderboard's scores: Base, Static, Dynamic, Overall
```

A task is named `<suite>_t<i>_<case>`; the test tasks are spatial 0 and 8, object 1 and 8, goal 3 and 6, libero_10 5 and
8. `skills/liberopro2/` has one skill per task, for all its perturbations. A cell is a suite under one perturbation; Base
is the mean over the four unperturbed cells, Static over 87 cells and Dynamic over 80, the categories over their cells,
and Overall over all 167 perturbed cells, as on the leaderboard (success rate, %; the leaderboard's entries as of
17 December 2026). Each method uses its own episodes. Fi-1-Preview ran one episode per test instance (339 in total).

| | HexaShell, without skills | HexaShell, with skills | Fi-1-Preview | Noe-0-Preview | CloudRobo-WM |
|---|---|---|---|---|---|
| Base | 83.8 | **100.0** | **100.0** | 99.6 | 99.6 |
| **Static** | 74.7 | **90.3** | 83.3 | 79.7 | 77.3 |
| – Condition | 68.5 | **85.0** | 77.4 | 79.7 | 72.3 |
| – Environment | 77.9 | **94.1** | 91.1 | 83.7 | 93.0 |
| – Observation | 78.8 | **97.1** | 79.2 | 75.1 | 49.4 |
| – Execution | 77.5 | **88.8** | 37.5 | 5.0 | 30.4 |
| – Robot | 73.8 | 83.1 | **100.0** | 99.2 | 96.9 |
| – Language | 86.2 | **100.0** | **100.0** | **100.0** | 98.8 |
| **Dynamic** | 76.6 | **91.4** | 86.3 | 85.1 | 84.3 |
| – Condition | 67.1 | **81.0** | 77.1 | 66.5 | 68.4 |
| – Environment | 82.1 | **97.9** | 83.3 | 84.0 | 75.0 |
| – Observation | 81.9 | **99.1** | 84.4 | 96.4 | 94.7 |
| – Execution | 75.0 | 86.2 | 91.7 | 95.3 | **98.6** |
| – Robot | 82.1 | 97.5 | **100.0** | 93.6 | 92.5 |
| – Language | 85.0 | **100.0** | **100.0** | 99.6 | 98.8 |
| **Overall** | 75.6 | **90.8** | 84.7 | 82.3 | 80.7 |

- **Counts.** 2,572 of 3,390 episodes without skills and 3,090 with them; the skills gain 573 episodes and lose 55. On all
  20 test seeds, which only the version with skills ran, the overall rate is 90.9 (6,191 of 6,780 episodes).
- One task accounts for more than half of the difference: in `libero_goal_t3` (open the top drawer and put the bowl inside)
  the agent without skills fails all 420 episodes, and with them it succeeds in 322.
- With skills an episode took 6.1 replies and 95 s on average, without them 8.5 replies and 119 s. Of the 300 failures with
  skills, 226 ran out of steps and the agent ended 74.
- After the test, the skills of the cells that failed most were revised. The revisions were checked only on new seeds
  (172–191) and do not enter the results above; `skills/liberopro2/` holds the revised skills.

<a id="liberopro"></a>

## LIBERO-PRO

The same runners and scoring as for [RoboCasa365](../README.md#robocasa-eval), with `libero` as the first word of each list
line:

```bash
source config/env.sh
$HEXASHELL_PYTHON -m hexashell.benches.run --bench libero --task libero_goal_swap_t3 --seed 20 --set skills=yes \
    --out results/demo
# the test list: 1560 episodes
mkdir -p logs && $HEXASHELL_PYTHON -c 'from hexashell.benches.libero.protocol import TEST_SEEDS, test_tasks
for task in test_tasks():
    for seed in TEST_SEEDS: print("libero", task, seed)' > logs/libero_test.todo
SETS="skills=yes" python3 scripts/bench_pool.py libero_test 0,0,1,1 4
python3 scripts/bench_score.py results/libero_test
```

LIBERO-PRO perturbs each of LIBERO's four suites (spatial, object, goal, 10) in one way at a time. We test four of
its perturbations: the objects start in exchanged places (`_swap`), the objects look different (`_object`), the
instruction is reworded (`_lan`), and another task in the same scene (`_task`): 16 suites of ten tasks
(`<suite>_t<i>`, e.g. `libero_goal_swap_t3`), of which four have no initial states in LIBERO-PRO's release, so 156
tasks. Seed `s` starts from the task's initial state `s`; seeds 0–9 are for learning, 10–19 for validation, 20–29 the
test: 1560 episodes. The scene settles for 10 control steps, as in LIBERO-PRO's own evaluation; then its step limit
for the suite applies (20 Hz control steps: 220 for spatial, 280 object, 300 goal, 520 for libero_10), with at most
40 replies and two hours. Success is LIBERO's goal check. The 71 tasks with a skill are those that failed in the
learning round (no skills) or in the validation round. The skills were learned and checked on development seeds; no record
of a test seed went into them. The test used the settings of benches.yml with skills on and a picture window of 20/14:

| Suite | `_swap` | `_object` | `_lan` | `_task` | All |
|---|---|---|---|---|---|
| libero_spatial | 97/100 | 90/100 | 96/100 | 77/80 | 360/380 |
| libero_object | 96/100 | 100/100 | 100/100 | 100/100 | 396/400 |
| libero_goal | 99/100 | 100/100 | 98/100 | 100/100 | 397/400 |
| libero_10 | 94/100 | 79/90 | 96/100 | 87/90 | 356/380 |
| **All** | 386/400 | 369/390 | 390/400 | 364/370 | **1509/1560 (96.7%)** |

- The tasks with a skill scored 696/710, the others 813/850 (they were the ones that never failed in learning, so
  some drop on new initial states was expected).
- **Without skills**, on the validation initial states (10–19): 1222/1560 (78.3%), from the validation round of the
  102 tasks that had no skill then, and a run with skills off for the other 54. These 54, the tasks of the first round
  of skills (not seen when those skills were written), scored 252/540 without their skills and 531/540 with them
  (episode by episode +286/−7).

  | Suite, without skills | `_swap` | `_object` | `_lan` | `_task` | All |
  |---|---|---|---|---|---|
  | libero_spatial | 87/100 | 83/100 | 82/100 | 74/80 | 326/380 |
  | libero_object | 92/100 | 70/100 | 82/100 | 84/100 | 328/400 |
  | libero_goal | 76/100 | 78/100 | 84/100 | 68/100 | 306/400 |
  | libero_10 | 70/100 | 56/90 | 80/100 | 56/90 | 262/380 |
  | **All** | 325/400 | 287/390 | 328/400 | 282/370 | **1222/1560 (78.3%)** |

- All 51 failures ran out of steps or ended with too few left. libero_10_object_t3 failed all ten (in every round;
  its bowl seems too wide for the drawer to close over it).
