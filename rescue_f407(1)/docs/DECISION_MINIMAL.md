# 最简决策机 v0（2026-11-17）

本版目标：先让实车跑通“开局交棒 → 八点搜索 → 单块围取 → 投放 → 后退/转身 → 继续搜索”。
所有实现集中在 `Core/decision/`，其他目录只做调用；没有 STOP/EXIT 终态。

## 目录与接入

| 文件 | 作用 |
|---|---|
| `Core/decision/decision.h` | 公开入口、只读状态快照 |
| `Core/decision/decision.c` | 状态机、候选选择、私有辅助函数 |
| `test/decision_host_check.c` | 主机状态流检查 |

其他目录只改两处：

1. `CMakeLists.txt`：加入 `Core/decision/decision.c` 和 `Core/decision` include；
2. `Core/Src/main.c`：
   - `World_Init` 后调用 `Decision_Init(HAL_GetTick())`；
   - 主循环 `Motion_Tick` 后：未接管时继续 `Startup_Step`，然后每轮 `Decision_Step`；
   - `Pose_Step` 的 stationary 参数加 `!Decision_Active()` 门控。

运动、场地、定位、开局、World 的实现文件均未改动。

## 状态流

```text
WAIT_STARTUP
  ├─ Startup_Done() 或 30 s 超时
  └─> SEARCH_GO ──到点──> SEARCH_SCAN
          ^                    │
          │                    ├─ 命中候选 ─> CAPTURE_GO → CAPTURE_ALIGN
          │                    │                 → CAPTURE_SETTLE → CAPTURE_LOWER
          │                    │                 → DELIVER_GO → DELIVER_ALIGN
          │                    │                 → DELIVER_SETTLE → DELIVER_RAISE
          │                    │                 → DELIVER_REVERSE → DELIVER_TURN
          │                    │                 → SEARCH_GO
          │                    └─ 转满一圈/受阻 ─> 下一个观察点
          └─ 观察点受阻 ─> 下一个观察点
```

- 搜索：8 个观察点，半径 600 mm；每点逆时针 1.5 rad/s 转 360°。
  扫描中一旦 `WORLD_READY` 命中候选，就中断本轮圆周进入围取；没命中才转满一圈换点。
- 候选：危险块（type 3）跳过；己方安置区内的块跳过；停靠点超出硬边界 100 mm 余量的跳过。
- 解锁：先只抓普通块（type 0）；至少投成一个普通块后，才允许核心（type 1）/伤员（type 2）。
- 围取：目标位于车体前方 100.0 mm（捕获中心）；轮轴停靠点 = 目标 − 车头方向 × 100.0 mm。
  到点后先转向目标，再稳定 150 ms，再降围挡。
- 投放：普通/核心去己方物资区，伤员去己方伤员区；到 `Field_GetDropPose` 停靠点后
  转向区内，稳定 150 ms，再升围挡。围挡升到 UP 即视为投放成功。
  默认 `FIELD_OWN_SIDE = FIELD_SIDE_BLUE`（下侧=蓝），现场可改
  `g_field_own_side` 或调用 `Field_SetOwnSide()`；默认物资停靠点为
  `(150, -1110.90, -90°)`，伤员停靠点为 `(-150, -1110.90, -90°)`。
- 退出：成功后后退 300 mm，再原地转 180°，然后回最近观察点继续搜索。
  从停靠开始到 180° 转完成前，不读取候选，不响应任何物块，包括蓝色危险。
- 失败：观察点/扫描/围取受阻 → 停 300 ms，换下一个观察点；
  携带货物时投放受阻 → 原地重试 3 次，再后退 200 mm 重试，不带着货物去搜索。
- 没有任何终态；所有分支都会回到搜索或继续投放。

## 实车调试快照

公开只读快照：

```c
extern DecisionStatus g_decision_status;
const DecisionStatus *Decision_GetStatus(void);
```

在 ELF 里可直接找符号：

```sh
arm-none-eabi-nm -S build/Debug/v1.0.elf | grep g_decision_status
```

字段：

| 字段 | 含义 |
|---|---|
| `magic` | `0x44454331`（'DEC1'） |
| `state` | 状态编号，见下表 |
| `active` | 1=决策已接管 |
| `now_ms` | 最后一次 `Decision_Step` 的 tick |
| `observation_index` | 当前观察点 0..7 |
| `recover_count` | 围取/观察点失败回退次数 |
| `capture_count` | 围挡降下完成次数 |
| `deliver_count` | 围挡升上完成次数 |
| `normal_delivered` | 已投放普通块数 |
| `unlocked` | 1=已允许核心/伤员 |
| `holding_cargo` | 1=围挡里有货，正在投放/重试 |
| `target_type` | 当前目标视觉类别；255=当前没有选中目标 |
| `last_result` | 最近 `Motion_GetResult()`：0 IDLE / 1 RUNNING / 2 DONE / 3 BLOCKED |
| `deliver_retries` | 当前投放重试计数 |
| `target_field` | 选中目标的场地坐标 |
| `capture_stop` | 本次围取轮轴停靠点 |
| `drop_pose` | 本次投放停靠点 |
| `capture_heading` | 围取朝向（rad） |

状态编号：

| 值 | 状态 |
|---:|---|
| 0 | WAIT_STARTUP |
| 1 | SEARCH_GO |
| 2 | SEARCH_SCAN |
| 3 | CAPTURE_GO |
| 4 | CAPTURE_ALIGN |
| 5 | CAPTURE_SETTLE |
| 6 | CAPTURE_LOWER |
| 7 | DELIVER_GO |
| 8 | DELIVER_ALIGN |
| 9 | DELIVER_SETTLE |
| 10 | DELIVER_RAISE |
| 11 | DELIVER_REVERSE |
| 12 | DELIVER_TURN |
| 13 | DELIVER_RETRY |
| 14 | DELIVER_BACKOFF |
| 15 | RECOVER |

## 本版明确不做

- 推散（DISPERSE）尚未实现；搜索不到候选项时继续换点，不主动推块。
- 围取路径遇到未选中块时的“能围就围、围不进就推散”尚未实现；当前只围一个选中块。
- 180° 转完成后的“去观察点途中打断”尚未实现；只在观察点扫描时选块。
- 没有货物传感器；“围挡 DOWN=抓到、UP=投放成功”是合同判据，不是物理检测。
- 没有视觉延迟补偿；候选使用 `World` 当前快照。
- 伤员/核心多块聚集时，围挡可能物理上带起不止一个；本版选择逻辑只指定一个目标。
- 没有场界扫掠；只对围取停靠点做 100 mm 硬边界余量检查。

这些项等实车第一轮暴露问题后再加规则，符合“先跑通最简流程”的要求。

## 验证

- 主机：`test/run_world_checks.py` 12/12，GCC 4.9.2，O2 与 O0 均通过；
  新增 `decision` 用例覆盖：观察点、扫描命中、捕获、投放、投放受阻重试、
  普通块解锁、未解锁忽略核心、观察点受阻换点、开局 30 s 超时兜底。
- ARM Debug：Flash `56992 B (10.87%)`、RAM `8608 B (6.57%)`；
  `g_decision_status` 当前在 `0x200014D4`，大小 `0x60`（以实际 ELF map 为准）。
- HwTest / RouteTest / MotorTest / WheelZeroTest 均重新构建通过。
- 未做实车决策验证；第一次实车测试按下面清单进行。

## 第一次实车测试清单

1. 轮子架空或场地净空、有人值守、急停可用；车按 `START_POSE_ID=2` 摆放。
2. 烧 `build/Debug/v1.0.elf`，观察开局：围挡 UP、静止校零约 3 s、朝中心、去最近观察点。
3. 确认 `g_decision_status.active` 从 0 变 1，`state` 进入 1（SEARCH_GO）。
4. 观察八点搜索：`observation_index` 递增，`state` 在 1/2 之间切换；每点逆时针转。
5. 放一个普通块在观察点附近，确认 `state` 进入 3→4→5→6，`holding_cargo` 变 1。
6. 确认去投放点、升围挡后 `deliver_count=1`、`normal_delivered=1`、`unlocked=1`，
   然后 `state` 11→12，最后回 1。
7. 再放核心/伤员，确认能被选中；伤员应去伤员区。
8. 人为挡住观察点或投放点，确认 `recover_count` 或 `deliver_retries` 增长，
   但 `state` 不进入任何 STOP/EXIT，仍继续主循环。
