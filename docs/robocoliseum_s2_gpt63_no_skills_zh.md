# RoboColiseum 第二赛季 · GPT-6.3-Astra 无技能本地评测

[English](robocoliseum_s2_gpt63_no_skills.md) · [逐任务 CSV](robocoliseum_s2_gpt63_no_skills.csv) · [主办方评测结果](../README_zh.md#robocoliseum-eval)

HexaShell 使用 GPT-6.3-Astra（`xhigh`）并关闭任务技能后，在本地测试集的 296 个回合中成功 130 次，**成功率为 43.92%**。计入部分得分后，逐回合均分为 **53.50/100**。

| 分榜 | 成功回合 / 总回合 | 成功率 | 均分（满分 100） |
|---|---:|---:|---:|
| 精细操作 | 30/48 | 62.50% | 73.67 |
| 跨本体 | 68/144 | 47.22% | 56.06 |
| 全身控制 | 18/36 | 50.00% | 59.33 |
| 灵巧操作 | 14/68 | 20.59% | 30.78 |
| **总计** | 130/296 | 43.92% | 53.50 |

成功率按模拟器的 `success` 标记统计。均分按每个回合的 `score` 计算，包含部分得分。两项指标都按回合等权汇总。主办方评测的 GPT-6.2-Astra 使用了技能，总分 54.08 是四个分榜得分的平均值。两次评测的模型、样本和汇总方式不同，不能据此判断技能的影响。

## 逐任务结果

表中沿用[配置文件](../hexashell/benches/robocoliseum/protocol.py)中的任务名。跨本体任务按机器人分别统计。“—”表示本地没有可用结果。

### 精细操作 (`finemanip`)

| 任务 | 机器人 | 成功回合 / 总回合 | 成功率 | 均分（满分 100） |
|---|---|---:|---:|---:|
| `insert_building_block` | AgiBot G2 (CTEK 90D) | 6/6 | 100.00% | 100.00 |
| `insert_coin_into_money_box` | AgiBot G2 (CTEK 90D) | 3/6 | 50.00% | 68.67 |
| `insert_ethernet_cable` | AgiBot G2 (CTEK 90D) | 5/6 | 83.33% | 86.00 |
| `insert_straw_into_milk_tea_cup` | AgiBot G2 (CTEK 90D) | 1/6 | 16.67% | 43.33 |
| `install_bearing_shaft_seat5mm` | AgiBot G2 (CTEK 90D) | 4/6 | 66.67% | 80.00 |
| `phone_packaging` | AgiBot G2 (CTEK 90D) | 4/6 | 66.67% | 76.00 |
| `plug_charging_cable_into_phone` | AgiBot G2 (CTEK 90D) | 3/6 | 50.00% | 63.33 |
| `put_the_cap_on_the_pen_new` | AgiBot G2 (CTEK 90D) | 4/6 | 66.67% | 72.00 |

### 跨本体 (`crsemb`)

| 任务 | 机器人 | 成功回合 / 总回合 | 成功率 | 均分（满分 100） |
|---|---|---:|---:|---:|
| `hang_cups_on_cup_tree` | AgiBot G2 (OmniPicker) | 3/6 | 50.00% | 58.00 |
| `hang_cups_on_cup_tree` | AgiBot G1 (OmniPicker) | 2/6 | 33.33% | 44.00 |
| `hang_cups_on_cup_tree` | ARX One | 2/6 | 33.33% | 44.00 |
| `hang_cups_on_cup_tree` | AgileX | 2/6 | 33.33% | 44.00 |
| `keyboard_keycap_swap` | AgiBot G2 (OmniPicker) | 4/6 | 66.67% | 69.33 |
| `keyboard_keycap_swap` | AgiBot G1 (OmniPicker) | 2/6 | 33.33% | 38.67 |
| `keyboard_keycap_swap` | ARX One | 5/6 | 83.33% | 84.67 |
| `keyboard_keycap_swap` | AgileX | 3/6 | 50.00% | 54.00 |
| `open_short_trash_can_and_throw_garbage` | AgiBot G2 (OmniPicker) | 6/6 | 100.00% | 100.00 |
| `open_short_trash_can_and_throw_garbage` | AgiBot G1 (OmniPicker) | 6/6 | 100.00% | 100.00 |
| `open_short_trash_can_and_throw_garbage` | ARX One | 5/6 | 83.33% | 88.67 |
| `open_short_trash_can_and_throw_garbage` | AgileX | 6/6 | 100.00% | 100.00 |
| `pour_50ml_into_graduated_cylinder` | AgiBot G2 (OmniPicker) | 4/6 | 66.67% | 72.00 |
| `pour_50ml_into_graduated_cylinder` | AgiBot G1 (OmniPicker) | 0/6 | 0.00% | 16.00 |
| `pour_50ml_into_graduated_cylinder` | ARX One | 4/6 | 66.67% | 72.00 |
| `pour_50ml_into_graduated_cylinder` | AgileX | 0/6 | 0.00% | 16.00 |
| `scrape_chicken_bone_into_bin` | AgiBot G2 (OmniPicker) | 2/6 | 33.33% | 68.00 |
| `scrape_chicken_bone_into_bin` | AgiBot G1 (OmniPicker) | 2/6 | 33.33% | 45.33 |
| `scrape_chicken_bone_into_bin` | ARX One | 4/6 | 66.67% | 74.67 |
| `scrape_chicken_bone_into_bin` | AgileX | 0/6 | 0.00% | 8.00 |
| `write_uppercase_letter_with_pen` | AgiBot G2 (OmniPicker) | 0/6 | 0.00% | 16.00 |
| `write_uppercase_letter_with_pen` | AgiBot G1 (OmniPicker) | 1/6 | 16.67% | 30.00 |
| `write_uppercase_letter_with_pen` | ARX One | 4/6 | 66.67% | 72.00 |
| `write_uppercase_letter_with_pen` | AgileX | 1/6 | 16.67% | 30.00 |

### 全身控制 (`wbc`)

| 任务 | 机器人 | 成功回合 / 总回合 | 成功率 | 均分（满分 100） |
|---|---|---:|---:|---:|
| `clean_the_blackboard` | AgiBot G2 (CTEK 90D) | — | — | — |
| `deliver_tissues` | AgiBot G2 (CTEK 90D) | 0/6 | 0.00% | 32.00 |
| `match_and_pick_from_conveyor` | AgiBot G2 (CTEK 90D) | 6/6 | 100.00% | 100.00 |
| `open_the_door` | AgiBot G2 (CTEK 90D) | 5/6 | 83.33% | 88.67 |
| `open_the_roller_shutter` | AgiBot G2 (CTEK 90D) | 0/6 | 0.00% | 16.00 |
| `pick_up_trash` | AgiBot G2 (CTEK 90D) | — | — | — |
| `put_the_plates_on_the_shelf` | AgiBot G2 (CTEK 90D) | 6/6 | 100.00% | 100.00 |
| `transport_cartons_to_table` | AgiBot G2 (CTEK 90D) | 1/6 | 16.67% | 19.33 |

### 灵巧操作 (`dexmanip`)

| 任务 | 机器人 | 成功回合 / 总回合 | 成功率 | 均分（满分 100） |
|---|---|---:|---:|---:|
| `cover_cup_lid` | AgiBot G2 (Wuji) | 4/6 | 66.67% | 72.00 |
| `pick_up_a_package` | AgiBot G2 (Wuji) | 2/6 | 33.33% | 62.68 |
| `stack_bowls` | AgiBot G2 (Wuji) | 6/6 | 100.00% | 100.00 |
| `take_the_book` | AgiBot G2 (Wuji) | 2/6 | 33.33% | 33.33 |
| `take_the_scissors` | AgiBot G2 (Wuji) | 0/6 | 0.00% | 12.00 |
| `cloth_hanger` | AgiBot G2 (Wuji) | 0/6 | 0.00% | 7.54 |
| `drawstring_bag` | AgiBot G2 (Wuji) | 0/6 | 0.00% | 12.67 |
| `fold_cloth` | AgiBot G2 (Wuji) | 0/6 | 0.00% | 17.92 |
| `wok_flip` | AgiBot G2 (Wuji) | 0/10 | 0.00% | 0.00 |
| `rubik_cube_solve` | AgiBot G2 (Wuji) | 0/10 | 0.00% | 18.40 |

## 本地评测设置

- 2026 年 12 月 22 日的本地评测使用 HexaShell 1.5 和 Genie Sim 3.6。在 Isaac Sim 任务中，模型推理期间暂停物理仿真。
- 评测覆盖 50 个配置中的 48 个。擦黑板和捡垃圾在本地未能启动，排除了对应的 12 个回合。
- 魔方和颠锅各测实例 0–9，其余已测配置各测实例 2、3、4、7、8、9。每个实例只计一次。遇到网关错误的回合重跑后，以有效结果计分。超时和用尽回复次数的回合保留在分母内。
- 全身控制每回合最多 160 次回复、120 分钟，其他分榜为 80 次回复、90 分钟。每次回复上限为 8,192 个 token。
