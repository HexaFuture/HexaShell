# RoboColiseum Season II · Local GPT-6.3-Astra results without skills

[简体中文](robocoliseum_s2_gpt63_no_skills_zh.md) · [Per-task CSV](robocoliseum_s2_gpt63_no_skills.csv) · [Official leaderboard results](../README.md#robocoliseum-eval)

HexaShell succeeded in **130 of 296 local test episodes (43.92%)** using GPT-6.3-Astra at `xhigh` with task skills disabled. Its mean score including partial credit was **53.50/100**.

| Track | Successes / episodes | Success rate | Mean score (0–100) |
|---|---:|---:|---:|
| Fine manipulation | 30/48 | 62.50% | 73.67 |
| Cross-embodiment | 68/144 | 47.22% | 56.06 |
| Whole-body control | 18/36 | 50.00% | 59.33 |
| Dexterous manipulation | 14/68 | 20.59% | 30.78 |
| **Overall** | 130/296 | 43.92% | 53.50 |

Success rate counts episodes where the simulator reported `success=true`. The mean score includes partial credit from the simulator’s `score` field. Both metrics give each episode equal weight. The official 54.08 for GPT-6.2-Astra with skills averages the four track scores. The two evaluations differ in model, episode set and aggregation, so they cannot isolate the effect of skills.

## Per-task results

Task names match the [benchmark adapter](../hexashell/benches/robocoliseum/protocol.py). Each cross-embodiment task has one row per robot. A dash means no local result was available.

### Fine manipulation (`finemanip`)

| Task | Robot | Successes / episodes | Success rate | Mean score (0–100) |
|---|---|---:|---:|---:|
| `insert_building_block` | AgiBot G2 (CTEK 90D) | 6/6 | 100.00% | 100.00 |
| `insert_coin_into_money_box` | AgiBot G2 (CTEK 90D) | 3/6 | 50.00% | 68.67 |
| `insert_ethernet_cable` | AgiBot G2 (CTEK 90D) | 5/6 | 83.33% | 86.00 |
| `insert_straw_into_milk_tea_cup` | AgiBot G2 (CTEK 90D) | 1/6 | 16.67% | 43.33 |
| `install_bearing_shaft_seat5mm` | AgiBot G2 (CTEK 90D) | 4/6 | 66.67% | 80.00 |
| `phone_packaging` | AgiBot G2 (CTEK 90D) | 4/6 | 66.67% | 76.00 |
| `plug_charging_cable_into_phone` | AgiBot G2 (CTEK 90D) | 3/6 | 50.00% | 63.33 |
| `put_the_cap_on_the_pen_new` | AgiBot G2 (CTEK 90D) | 4/6 | 66.67% | 72.00 |

### Cross-embodiment (`crsemb`)

| Task | Robot | Successes / episodes | Success rate | Mean score (0–100) |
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

### Whole-body control (`wbc`)

| Task | Robot | Successes / episodes | Success rate | Mean score (0–100) |
|---|---|---:|---:|---:|
| `clean_the_blackboard` | AgiBot G2 (CTEK 90D) | — | — | — |
| `deliver_tissues` | AgiBot G2 (CTEK 90D) | 0/6 | 0.00% | 32.00 |
| `match_and_pick_from_conveyor` | AgiBot G2 (CTEK 90D) | 6/6 | 100.00% | 100.00 |
| `open_the_door` | AgiBot G2 (CTEK 90D) | 5/6 | 83.33% | 88.67 |
| `open_the_roller_shutter` | AgiBot G2 (CTEK 90D) | 0/6 | 0.00% | 16.00 |
| `pick_up_trash` | AgiBot G2 (CTEK 90D) | — | — | — |
| `put_the_plates_on_the_shelf` | AgiBot G2 (CTEK 90D) | 6/6 | 100.00% | 100.00 |
| `transport_cartons_to_table` | AgiBot G2 (CTEK 90D) | 1/6 | 16.67% | 19.33 |

### Dexterous manipulation (`dexmanip`)

| Task | Robot | Successes / episodes | Success rate | Mean score (0–100) |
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

## Local evaluation protocol

- We ran this test on December 22, 2026, using a HexaShell 1.5 build and Genie Sim 3.6. On Isaac Sim tasks, we paused physics during model inference.
- We evaluated 48 of the 50 configurations. The simulator failed to start the blackboard cleaning and trash pickup tasks locally, so we excluded those 12 episodes.
- We used instances 0–9 for the Rubik’s cube and wok flip tasks and 2, 3, 4, 7, 8 and 9 for each other evaluated configuration. Each instance counts once. We reran episodes interrupted by gateway errors and counted their valid retries. Episodes that reached a time or reply limit remain in the denominator.
- Whole-body control allowed 160 replies and 120 minutes per episode. The other tracks allowed 80 replies and 90 minutes. Each reply had an 8,192-token limit.
