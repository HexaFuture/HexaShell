# HexaShell 工作台

[English](board.md)

在装有策略环境的机器上，从仓库根目录运行下面的命令。网页使用本地静态资源，无需安装前端依赖。

```sh
python -m hexashell.board --port 8765 --gpus 0,1 \
  --model gpt-6.3-astra --model gpt-6.2-astra --skydive-model gpt-6.1-terra \
  --franka-sim --records 'results/dojo/*' --records 'results/benches/robocoliseum/*'
```

服务只监听 127.0.0.1。远程访问时，在自己的电脑上运行以下命令，将 HOST 换成机器的 SSH 别名。

```sh
ssh -L 8765:127.0.0.1:8765 HOST 'cat ~/.local/state/hexashell/board-8765.url && sleep infinity'
```

本机用 `cat ~/.local/state/hexashell/board-8765.url` 查看链接，在浏览器中打开完整链接。保管好这个链接，持有人可以查看轨迹并操作已启用的设备。链接每次启动重新生成，浏览器读完后会从地址栏移除访问码。只有通过认证的请求能列出或操作任务。不要把服务代理到公网。

## 使用

- 左栏新建任务。Dojo 读取本机资产中的任务、seed 和 layout，Coliseum S2 读取协议中的任务、分组和 instance。魔方和炒锅的自定义场景按协议绑定 seed。看板不会随机补换用户选择的布局。真机页可选设备、输入指令。
- 运行时显示已提交给沙箱的 Python 代码、当前工具、耗时、返回值和错误。执行过程可以暂停回放、逐段查看或回到实时。Dojo 和 Coliseum 同时显示主视角、左腕和右腕。点击侧图切换主视角，点击主图或模型观察图放大。未保存新帧的片段标明初始画面或上次画面。真机按设备实际相机显示。播放速度控制浏览器切换记录的速度，暂停回放不会暂停机器人。一个看板同时启动一局。停止操作只针对本看板当前启动的任务。
- `--records` 可重复指定，值为匹配到**单局目录**的带引号通配符。历史回放只读。点击载入配置可以重新选用已安装的模型和场景。历史 S2 动作帧按动作顺序关联到代码，旧记录缺少对应事件时只作近似对齐。
- 看板新局位于 `results/board/<id>/`，用 `--out` 覆盖。启动参数摘要和进程日志分别是 `job.json`、`runner.log`。Dojo 详细日志在 `logs/board_<id>.log`。S2 详细日志在单局上级的 `runs/*/bench.log`。可选 `--analysis DIR` 读取 Dojo 汇总目录的 `summary.json`、`timing.tsv` 和 `group_stats.tsv`，显示分项耗时和逐任务对照。批次结束后，如有同目录的 `attribution.tsv`，评测概览还可切换共同成功样本和无重试子集，对照新旧阶段和变化因素。表格使用 `scope, n, group, name, old_s, new_s, delta_s, points, share` 这九列，按制表符分隔。节省秒数为原版减新版，降幅以原版总时长为分母，净节省占比以总节省为分母。
- 只有看板启动的局默认写入 `scene.json` 和 `live.json`。仿真预览使用缓存画面，真机沿用现有采集时点。预览不进入模型对话。开局图、显式 `robot.look()`、20/10 等距抽样和 `HEXASHELL_IMAGES_MAX=0` 的行为与命令行一致。模型工具、回执、轨迹主体和 SFT 导出沿用现有协议。

## 运行环境

- Dojo 使用 `config/env.sh` 或 `--env` 与 `scripts/run_one.sh`。XPolicyLab 的 `policy/HexaShell` 应指向本仓库的 `xpolicylab/HexaShell`。也可以用 `HEXASHELL_DOJO_POLICY` 选择指向当前部署的独立 policy。需要支持 `ROBODOJO_LAYOUT_IDS` 的 SeedManager。Open 任务仍需服务端设置 `OPEN=1`。仅在需要隔离仿真共享内存且支持 user namespace 时使用 `--private-shm`。
- Coliseum S2 使用 `hexashell.benches.robocoliseum.run`。先按[安装说明](../scripts/setup/README.md)准备 Genie Sim 3.6、Docker 镜像和 GPU。启动前设置 `GENIESIM_SOURCE` 和 `GENIESIM_ASSETS`。模型和服务配置沿用 `config/benches.yml` 和服务端环境变量。用 `--gpus` 选择可用的设备，自动选择其中空闲显存最多的卡。显存检查不预留配额。
- `--franka-sim` 在进程内启动独立的 FR3 运动学模拟服务，只用于验证流程。默认没有物理设备。连接硬件时，在有现场操作员的机器上预先设置对应的 `URAI_URL` 或 `FRANKA_URL` 及服务所需的认证环境变量，启动时明确加 `--robot urai` 或 `--robot franka`。FR3 真机和模拟器不能同时启用。浏览器不能指定服务地址、脚本、文件路径或命令。
- 真机任务每次都需要现场确认，执行完整 cell。原有机器人端的权限、碰撞检查与执行联锁仍然生效。停止会终止本次策略，并对本次尚未完成、能核实 ID 的计划向机器人服务请求取消。网页无法代替硬件急停。若无法确认停止，立即在现场检查设备。真机完成报告来自模型，`success` 保持空值。

## PyRUA Skydive 网关

`--model` 和 `--skydive-model` 默认使用 Chat Completions，Skydive 通过 `max_completion_tokens` 设置输出上限。启动看板前设置 `HEXASHELL_API_PROTOCOL=responses` 可切换至 Responses，此时通过 `max_output_tokens` 设置输出上限。两种协议都沿用 HexaShell 的多图上下文、工具调用和重试保护。看板的 Skydive 模型默认使用 low 推理强度，可以通过服务端的 `HEXASHELL_REASONING_EFFORT` 覆盖。普通 OpenAI 模式仍是默认值。两种模式在 Dojo 和 S2 的 SSE 请求上默认提前执行已完整的语句，`HEXASHELL_STREAM_EXEC=0` 关闭。真机和离线脚本始终等待完整 cell。中途断流时，之前执行的语句可能已经产生效果。

PyRUA 的模拟器可单独使用 `hexashell.runtime.skydive.ApiPipe` 作为 SimPipe 实现。它从 `session_config` 读取 `context`，从 HexaShell 的 Settings 读取网关配置，通过 `frame` 接收显式发布的 1280×720 RGB3 或 I420 画面，通过 `append` 或 `event` 接收任务与结果。调用 `read()` 获取当前命令，执行端按原协议回传同一 command_id 的 pyrua.result，也支持分片结果。

| 模式 | 行为 |
|---|---|
| `one` | 每次请求一条命令 |
| `stream` | 边生成边按顺序发送，最多 8 条，失败即丢弃后续命令 |
| `checked` | 默认采用流式命令，动作之后的 finish 需要单独确认 |

该适配器使用授权的模型网关，不提供 ChatGPT 私有实时视频会话。PyRUA 的 HUD 命令流单独运行，不能当作 HexaShell 的 Python 工具轨迹混入训练。
