# HexaShell board

[中文](board_zh.md)

Run the board from the repository root in the policy environment. It serves its own static files.

```bash
python -m hexashell.board --port 8765 --gpus 0,1 \
  --model gpt-6.3-astra --skydive-model gpt-6.1-terra \
  --records 'results/dojo/*' --records 'results/benches/robocoliseum/*'
```

The server listens on `127.0.0.1`. In another terminal, run
`cat ~/.local/state/hexashell/board-8765.url` and open the full URL. For a remote machine,
forward the port with `ssh -N -L 8765:127.0.0.1:8765 HOST`. Keep the URL private. Anyone
with access to the server and the URL can read records and control the enabled devices.
Restarting the board generates a fresh access code.

## Launch and replay

- **RoboDojo** reads the installed tasks, seeds and layouts. Configure `config/env.sh` or pass
  `--env FILE`. Point the XPolicyLab policy at this checkout's `xpolicylab/HexaShell` and
  install the [layout patch](../scripts/patches/robodojo-layout-ids.patch). Set `OPEN=1` to include Open tasks.
- **RoboColiseum Season II** uses the official task, split, instance and seed combinations.
  Follow the [Genie Sim setup](../scripts/setup/README.md) and set `GENIESIM_SOURCE` and
  `GENIESIM_ASSETS` before starting the server. The board selects the GPU with the most
  free memory among those listed in `--gpus`. It runs one episode at a time.
- **Replay** accepts repeated `--records` arguments. Each quoted glob should match episode
  directories. Select a camera to enlarge it, step through the Python calls, or return to
  live playback. Pausing playback leaves the episode running. Historical records are read-only.
  Older Season II records without exact timestamps use approximate frame alignment.
- **Timing** uses `--analysis DIR` to read `summary.json`, `timing.tsv` and `group_stats.tsv`.
  An optional `attribution.tsv` adds comparisons for paired successes and runs without retries.
  New episodes go under `results/board/<id>/` or `--out`. See `job.json` and `runner.log` there.

## Models and execution

Both `--model` and `--skydive-model` default to Chat Completions. In Chat mode Skydive uses
`max_completion_tokens`. Set `HEXASHELL_API_PROTOCOL=responses` before starting the board to
use Responses with `max_output_tokens`. Skydive defaults to low reasoning effort
on the board. Set `HEXASHELL_REASONING_EFFORT` to override it.
Both stream complete statements to the worker on RoboDojo and Season II. A statement can
take effect before a connection breaks. Set `HEXASHELL_STREAM_EXEC=0` to wait for the reply.
Replay previews do not add pictures to the model context.

PyRUA simulators can separately use `hexashell.runtime.skydive.ApiPipe` with 1280×720 RGB3
or I420 frames. The `one` mode issues one command per reply. The `stream` and `checked` modes
issue up to eight and stop at the first failed action. The default `checked` mode also
requires a separate reply for `finish` after other commands.

## Robots

Hardware is disabled by default. Use `--franka-sim` for a kinematic FR3 test.
For hardware, an operator must be present. Configure the existing URAI or Franka service
and credentials on the host and explicitly pass `--robot urai` or `--robot franka`.
Confirm each task locally and keep the physical emergency stop accessible.
The board requests cancellation of identified active plans when stopping an episode.
Check the device directly if cancellation is unconfirmed.
