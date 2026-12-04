# STM32 工程交接（2026-11-17）

> 作者：Claude Code
> 2026-11-17：第一、二阶段回退后，先完成驱动收口、场地单一配置、World 接入主循环、开局简化和运动限加速度；随后落地并接入最简 Decision v0（搜索/单块围取/投放/退出），推散与多块路径规则留待实车暴露后补。

> 审核校正：下文历史章节中的 RouteTest 板上状态、world 未接入、复制 main.c 的测试方法均已过期。最新板上状态须读取硬件确认；本文记录的最后一次烧录是 MotorTest。使用 CMake 的 BUILD_HW_TEST / BUILD_ROUTE_TEST / BUILD_MOTOR_TEST 自动选入口，不覆盖生产 main.c。

## 当前状态（2026-11-17 晚）

- **分支**：`main`，审查起点 HEAD `da628a9`（以下实现提交包含 `323ff7a`）（场地/开局 `446339a`，运动斜坡 `d47de2a`，受阻续跑 `323ff7a`），未 push。
- **保留实现**：`stage12-hold` = `b6f491b`，含第一/二阶段代码；`backup/gpt-rescue-20261116` = `e627737`，GPT 决策代码备份。两者都不在当前 `main` 使用。
- **当前主分支能力**：通信、Pose、World（已接入主循环）、Motion（20 ms 软件限加速度）、新 Startup、最简 Decision v0、Board 驱动、围挡/OLED/IMU。
- **Startup 流程**：`CALIBRATE`（围挡 UP + 3 s 静止校零）→ `FACE_CENTER` → `GO_OBSERVATION`（最近观察点）→ `DONE`；已删除 2 s 视觉等待、孤立块简判、400 mm 固定推散和 BLOCKED 终态。朝中心受阻直接进入观察点动作；观察点受阻换下一个点，遍历完继续轮转。`Startup_Done()` 后由 Decision 接管；开局一直不 Done 时 Decision 30 s 兜底接管，接管后 main 不再调用 `Startup_Step`。
- **场地配置**：`Core/field/field_config` 为单一来源。场地 ±1500 mm；四个 300×300 子区；8 个半径 600 mm 观察点；硬边界取己方两个子区的精确并集；四个子区各有一个投放停靠点，车头前缘到子区内边缘，轮轴 y=±1110.90，停靠容差 ±1 cm。
- **最简 Decision v0**：`Core/decision/`，八点搜索（每点逆时针 1.5 rad/s 转 360°，命中即中断）、单块围取（目标位于车体前方 140.1 mm）、普通块优先、投放成功=围挡 UP、后退 300 mm + 转 180° 后继续搜索；无 STOP/EXIT 终态。投放受阻保持货物原地重试，失败回搜索/换点。详见 `docs/DECISION_MINIMAL.md`。
- **投放/退出合同**：停靠后围挡升 UP 即视为成功，然后后退 → 向后转 180° → 去观察点；向后转完成前忽略所有物块（含蓝色危险），完成后才允许围取/推散打断。详见 `docs/DECISION_NOTES.md`。
- **World**：`main.c` 在 `Startup_Init` 后调用 `World_Init(own_zones)`，主循环 `Pose_Step` 后每轮调用 `World_Step`，无新帧也推进 500 ms 过期。
- **板上固件**：当前是 `WheelZeroTest` 自检固件，单轮零目标/USART2 错误恢复测试已完成，电机停止并失能；生产 ELF 未烧。烧录前整片备份在 `_flash_wheel_zero_20261117/before.bin`。
- **验证**：主机测试 12/12 PASS（O2 与 O0，GCC 4.9.2），新增 `decision` 状态流用例；ARM Debug 构建 Flash `56872 B (10.85%)`、RAM `8608 B (6.57%)`；HwTest/RouteTest/MotorTest/WheelZeroTest 均构建通过。

### 当前代码量（2026-11-17 决策 v0 后，按文本行计）

Core + Board + Hardware 的 .c/.h 共 8234 行；应用模块 comm/field/pose/world/motion/startup/decision 共 2070 行。旧表已移除，以免混用不含 field/decision 的历史口径。

最简 Decision v0 已落地并接入主循环。仍未做：推散、围取路径多块规则、去观察点途中打断、视觉延迟补偿（`VISION_DELAY_S=0.2`）、货物物理检测；路径/场界扫掠完全舍弃。场地定义和 World 接入已完成，`Core/field`、`Core/world`、`Core/decision` 都在当前 `main`。

## 历史状态（2026-11-16）
- **板上当前固件**：**RouteTest 硬件路线测试固件**（2026-11-16 烧录，`build/RouteTest/v1.0.elf`）。烧录后已 `-halt`，读 `DHCSR=0x00030003`（C_HALT/S_HALT=1），核心 halted，**未复位**；复位/断电重启后约 5.5 s（升框 2.5 s + 静止校零 3 s）自动开始八点路线并真实驱动电机。生产固件 `build/Debug/v1.0.elf` 已构建，但当前**不在板上**。
- **HwTest 固件**：零速/使能历史结果：`phase 0→1→2`、`ack_seen=1`、`failed=0`，连续两次两轮累计角在测试前后不变，未观察到位移。当前 `build/HwTest` 目录缓存可能指向生产 main，重新生成前先核对 `CMakeCache.txt` 与烧录 ELF，不能把目录名当固件身份。
- 已验证：真实 Nano 帧链路、CRC/长度/噪声恢复、轮位置查询、IMU 100 Hz 采样与 3 s 校零、视觉安置区纠偏、OLED 刷新、零速使能/失能握手、world 主机测试（10/10 + 5/5 故障注入）、路线主机仿真（8 个观察点各一圈，终点红色安置区中轴线前方 100 mm）。
- 未验证：RouteTest 实车路线、World 模块实车行为（已接入主循环但未上车）、完整救援决策；主机路线只验证理想运动学，不是实车精度。实车测试按要求暂不做。**RouteTest 会真实移动电机，复位前必须确认轮子架空或场地净空。**

## 关键时钟（必须保持）
本板 STM32F407VET6 的实际 HSE 是 **8 MHz**，不是 CubeMX 默认的 25 MHz。`SystemClock_Config` 必须保持：

```c
PLLM = 8; PLLN = 336; PLLP = RCC_PLLP_DIV2; PLLQ = 7;
```

同时 `HSE_VALUE = 8000000U`。**以后每次用 CubeMX 重新生成代码，生成后都要复查这几项**；否则 USART3 230400、SysTick 和所有时序都会错。详见记忆 `stm32f407-hse-8mhz`。

## 打开和配置
工程根目录为 CubeIDE/CMake 源码。出生位姿编号在 `Core/startup/startup.h` 的 `START_POSE_ID`；己方上/下侧在 `Core/field/field_config.h` 的 `FIELD_OWN_SIDE`。场地、子区、观察点半径 600 mm、四个子区停靠点都在 `field_config`；开局到点速度 200 mm/s、转向 1.2 rad/s 在 `startup.c`。电机地址左 1 右 2，电机 USART2；Jetson USART3 230400；IMU I2C1；OLED I2C2。舵机标定在 `Hardware/servo/app_config.h`。

## 启动后的调用链
`main.c` 初始化通信、轮、IMU、OLED、运动、围挡和开局（其中初始化定位和场地），随后用 `Pose_GetOwnZones()` 初始化 World，再 `Decision_Init`。while 每轮解析最新视觉、轮和 IMU 回包，再更新定位：`Pose_Step` → `World_Step` → `Motion_Tick` → 未接管时 `Startup_Step` → `Decision_Step`。World 和 Decision 每轮都调用；Decision 接管后 main 停止调用 `Startup_Step`，并把 `Pose_Step` 的 stationary 置 0。视觉帧在 `comm_frame()`，轮反馈经 `BoardWheels_Feedback()`，IMU 经 `BoardImu_Take()`；动作输出经 `BoardWheels_Set()` 发向 USART2。

## 生产构建
```sh
cmake -S . -B build/Debug -G Ninja -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake
cmake --build build/Debug
```
当前结果（2026-11-17 决策 v0 后）：Flash `56872 B (10.85%)`，RAM `8608 B (6.57%)`；RAM 主要来自 World 快照（约 1844 B）、field 配置和 Decision 状态/快照。

记录的最后一次烧录为 MotorTest；生产 ELF 未烧录。实际板上状态须读取确认，不能从构建目录名称推断。

## HwTest 非运动固件
HwTest 通过 `BUILD_HW_TEST=ON` 自动选择 `test/main_hw_test.c`，只调用 `TestNewHw_Init/Tick`。生产 `main.c` 不包含测试代码。

```sh
cmake -S . -B build/HwTest -G Ninja -DCMAKE_BUILD_TYPE=Debug \
  -DBUILD_HW_TEST=ON -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake
cmake --build build/HwTest
cmake --build build/Debug
```
当前 HwTest（world 合并后重建）：Flash `49320 B (9.41%)`，RAM `6560 B (5.00%)`。`test/test_new_hw.c/.h` 只在 `BUILD_HW_TEST=ON` 时编译，不会进入默认生产构建；HwTest 未调用 world，链接器会裁掉 world 静态快照。

## RouteTest 硬件路线测试

`test/route_hw.c/.h` + `test/main_route_test.c` 只在 `BUILD_ROUTE_TEST=ON` 时编译，不进入生产固件。构建时临时把 `test/main_route_test.c` 复制成 `Core/Src/main.c`，构建后立即用 git 恢复生产 main：

```sh
cp test/main_route_test.c Core/Src/main.c
cmake -S . -B build/RouteTest -G Ninja -DCMAKE_BUILD_TYPE=Debug \
  -DBUILD_ROUTE_TEST=ON -DBUILD_HW_TEST=OFF -DBUILD_TESTS=OFF \
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
  -DCMAKE_MAKE_PROGRAM=C:/Users/ASUS/cubecli/STM32CubeCLT_1.22.0/Ninja/bin/ninja.exe
cmake --build build/RouteTest
git checkout -- Core/Src/main.c
```

当前 RouteTest：Flash `53792 B (10.26%)`，RAM `6528 B (4.98%)`。行为：上电先升框，围挡 UP 后静止校零，随后朝中心转、到最近 600 mm 观察点，按圆周顺序走完八个点，每点原地转一整圈，最后到红色（上侧）安置区中轴线前方 100 mm，停车并显示 DONE。任何动作报告 `MOTION_BLOCKED` 会停车并显示 ERR。

2026-11-16 已烧录该 ELF 并用 `-halt` 停在复位入口，`DHCSR=0x00030003`；**没有复位，所以还没有开始跑路线**。复位后它会真实驱动电机，开始前必须确认：车按 `START_POSE_ID=2` 摆放、场地净空、轮子架空或有人值守、急停可用。

## 主机测试
world 测试脚本共 12 个可执行程序全部 PASS：`world_timing`、`world_stress`、`world_wire`、`world_check`、`pose_motion`、`startup`、`field`、`motion`、`comm`、`wheels`、`route`、`decision`。其中 `wheels` 使用当前工程修复后的 `BoardWheels`，输出已包含 `停止 → 使能 → 速度 → 零目标停止` 命令顺序。`route` 用真实 `Pose`/`Motion` 和模拟 IMU/轮速，从出生位姿走完八个观察点、每点原地一圈，最后到红色安置区中轴线前方 100 mm；终点前缘名义 y=1250，主机实测 y=1243.18，差约 6.8 mm，实车仍需重新标定前悬和停车容差。`decision` 用假的 Pose/World/Motion/Startup + 真实 Field，覆盖搜索、捕获、投放、受阻重试、解锁、观察点受阻换点、开局 30 s 超时兜底。

```sh
python test/run_world_checks.py --cc D:/DEV/Dev-Cpp/MinGW64/bin/gcc.exe
python test/run_world_mutations.py --cc D:/DEV/Dev-Cpp/MinGW64/bin/gcc.exe
```

已实测矩阵：

| 配置 | 结果 |
|---|---|
| MinGW GCC 4.9.2，O2（2026-11-17 决策 v0） | 12/12 PASS |
| MinGW GCC 4.9.2，O0（2026-11-17 决策 v0） | 12/12 PASS |
| MinGW GCC 11.2，O0/O3，UB trap（历史，尚未重跑 decision） | 10/10 PASS |
| 5 种临时故障注入 | 5/5 被断言检出 |
| `motion_turn_dynamics` 单独回归 | 40 个转向用例 + 冻结航向用例 PASS |

本机没有 host gcc 时，可用 `pip install ziglang` 后以 `python -m ziglang cc` 代替 `gcc`，并加 `-UNDEBUG` 确保 `assert` 生效。

## 最新帧世界模型（world）
已选择性合并 GPT 副本的 world 模块，保留当前工程的 IMU I2C 修复、电机 `FE 98` 显式停止、生产 `main.c` 和 HwTest 入口。新增/修改：

- 新增 `Core/world/world.c/.h`：最新视觉帧快照、车体→场地投影、READY/STALE/FAULT/NO_POSE 生命周期；无动态内存、无 ID、无决策、无电机命令。
- `Core/pose/pose.c/.h`：新增 `Pose_VisionReference()`、`Pose_GetOwnZones()`；视觉纠偏同步修正历史位姿和该帧参考，world 使用 `rx_ms` 对应的历史位姿，不用处理时刻的当前位姿。
- 顺序容错：`world.c` 的 `pose_pending` 让结构有效但暂无定位参考的同一帧在下一轮重试；先 `World_Step` 后 `Pose_Step` 不再永久丢失该帧。正式顺序仍要求 `Pose_Step` 在前。
- 历史纠偏收紧：`pose.c` 只改写不早于 `frame_ms` 的历史，避免把地标后验修正追溯写到更早位姿。
- `CMakeLists.txt`：加入 `Core/world/world.c` 和 `Core/world` include。
- 新增 `test/world_*`、`test/route_host_check.c`、`test/run_world_checks.py`、`test/run_world_mutations.py`、`docs/WORLD.md`。

**尚未接入主循环**：当前生产 `main.c` 没有调用 `World_Init` / `World_Step`；world 只编译、未运行，链接器已裁掉其静态快照。后续接入顺序必须是：

```c
Pose own_zones[2];
Pose_GetOwnZones(own_zones);
World_Init(own_zones);
```

每轮严格按 `comm_step → 驱动反馈 → Pose_Step → World_Step → Motion_Tick → 决策` 执行；`World_Step(now, comm_frame())` 必须在 `Pose_Step` 之后，且每轮都要调用以推进 500 ms 过期状态。`WorldSnapshot` 为 1844 B 静态内存，启用后需重新测量 RAM。`rx_ms` 是 32 端收帧时刻，不是相机曝光时刻；相机到车体的外参补偿和曝光延迟仍需 Jetson 与实车共同验证。

合并前备份在 `_before_world_merge_20261116/`；本轮顺序容错/历史纠偏前的 world/pose 原文件和差异在 `_before_order_fix_20261116/`。

## 真实 Nano → STM32 硬件在环
接线：PC `COM3`（CH340）230400 8N1 ↔ USART3；ST-Link SWD；共地。测试固件运行 `test/nano_hil.py`：

```sh
python test/nano_hil.py status --elf build/HwTest/v1.0.elf
python test/nano_hil.py comm   --elf build/HwTest/v1.0.elf
python test/nano_hil.py zone   --elf build/HwTest/v1.0.elf
python test/nano_hil.py enable --elf build/HwTest/v1.0.elf
```
脚本通过 `arm-none-eabi-nm` 自动找 `g_test_new_hw` / `s_frame` / `latest`，用 STM32CubeProgrammer CLI 读 RAM；默认 COM3、SN `190019000E0000474735544E`，可用参数覆盖。

### 已实测结果
| 项目 | 结果 |
|---|---|
| 正常帧 `N=1, type=4, x=123, y=-456, yaw=789` | `generation=1, count=1`，目标字段完全一致 |
| CRC 错帧 | `generation` 不变，拒绝 |
| `N=0` | `generation+1, count=0` |
| `N=32` | `generation+1, count=32`，target 0 与 target 31 均正确 |
| 700 B 噪声后恢复 | 下一帧正常发布 |
| `BoardWheels` 只查询 | `wheel_ok=1`，两轮角度/时间戳持续更新；`wheel_enabled=0` |
| 零速使能握手（修复后重跑） | 连续两次：6 s `enabled=1, failed=0, ack_seen=1`；8 s `enabled=0`；两轮累计角分别在测试前后保持 `-81.777°/19.957°` 与 `-81.766°/19.957°`，未观察到位移 |
| IMU 持续采样 | 2551 ms 内 `imu_ms` 增加 2541 ms（约 100 Hz），`Pose_Calibrated()=1` |
| 视觉纠偏 | `type=4,x=0,y=0,yaw=0` → `Δx=-30.0 mm, Δy=+30.0 mm, Δθ=+0.0502 rad` |

## IMU 修复记录（重要）
原 `board_imu.c` 用 `HAL_I2C_Mem_Read_IT` 的重复起始读 0x3B；在 F407 上会把 I2C1 卡在 `START/BUSY`，SDA 被拉低，`Pose_Calibrated()` 永远为 0。阻塞读 `WHO_AM_I` 和 14 字节数据均正常，说明传感器与接线没问题。

修复：
- 采样改为两次独立 IT 事务：`HAL_I2C_Master_Transmit_IT(0x3B)` → `HAL_I2C_Master_Receive_IT(14 B)`。
- `Board/board_i2c_irq.c` 增加 `HAL_I2C_MasterTxCpltCallback` / `HAL_I2C_MasterRxCpltCallback` 到 I2C1 的分发。
- `BoardImu_Init()` 增加 I2C1 总线恢复：关 I2C、9 个 SCL 时钟 + STOP、重新 `MX_I2C1_Init()`。
- 配置写之间保留 2 ms 总线空闲间隔。

## 电机零速/使能修复记录
第一次零速测试时电机出现移动。最可能的原因是 `BoardWheels_Enable(1)` 直接进入使能，随后用 `F6` 0 RPM 作为“零速”；X42S 在使能后可能短暂沿用上一次速度目标，且 `F6 0 RPM` 不是手册的显式停止命令。手册 5.3.15 的停止命令是 `FE 98`：

```text
[addr, FE, 98, sync, 6B]
```

修复（`Board/board_wheels.c`）：
- 新增 `TX_STOP`，广播两轮 `[1,FE,98,0,6B]` + `[2,FE,98,0,6B]`。
- 上电、使能、失能、以及 `Set(0,0)` 都先置 `stop_dirty`；优先级为 **停止 > 使能 > 速度 > 位置查询**。
- 使能顺序变为 **显式停止 → 使能 → 非零速度**；零目标只发停止，不再发 `F6 0 RPM`。
- `BoardWheels_Set()` 只在目标非零时置 `speed_dirty`。

重跑结果：6 s 使能、8 s 失能，`ack_seen=1`、`failed=0`、两轮累计角测试前后不变，未观察到位移。

## 双轮使能确认与围挡事件清理（2026-11-17）

原实现用广播 `[1,F3,AB,1,0,6B]` 同时使能两轮，但 X42S 广播运动命令默认只有地址 1 回包，地址 2 执行却不回包，因此无法确认右轮。修复（`Board/board_wheels.c`）：

- 使能/失能改为逐轮单发：先 `[1,F3,AB,值,0,6B]`，确认后再 `[2,F3,AB,值,0,6B]`；单轮命令地址 2 会回包。
- 只有两轮回包都有效（使能时状态字节须为 `0x02`）才置 `BoardWheels_Enabled()`；任一失败置 `EnableFailed()`、先补一条显式停止，再次 `BoardWheels_Enable(1)` 可重试。
- 等待回包期间若使能目标改变，旧回包作废，从停止重新开始。
- 停止优先级、零目标只发 `FE 98` 的行为不变。

围挡（`Hardware/servo/enclosure.c/.h`）删除无消费者的 `Enclosure_DoneEvent` / `Enclosure_TakeDone` 与 `g_done_*`，上层统一轮询 `Enclosure_GetState()`；已在目标位时 `Enclosure_Request()` 直接返回真。

验证：主机测试 10/10（O2，GCC 4.9.2）；O0 + UB trap 10/10（GCC 11.2）；`test/integration_wheels.c` 新增右轮使能回包无效的回归场景。ARM Debug 构建 Flash `50728 B (9.68%)`、RAM `6512 B (4.97%)`。只编译，未烧录，未驱动电机。

## 电机短距实车自检（2026-11-17）

用独立测试入口 `BUILD_MOTOR_TEST=ON` 烧录 `build/MotorTest/v1.0.elf`，探针 ST-Link SN `190019000E0000474735544E`，`freq=200`。该固件只初始化 GPIO + USART2，不启动 TIM3/舵机/IMU/OLED，不进入开局；动作一次后停在 FINISH，不循环。

- 动作参数：两轮 15 mm/s 前进，编码器角度到 15° 或 1.5 s 超时即停，再显式停止并失能；按轮径 65 mm 估算最多约 2 cm。
- 实测遥测（`g_test_motor_small_move`，地址 `0x200002B4`）：`state=4(FINISH)`、`stop_reason=1(到目标角)`、`enable_retries=0`、`enable_failed=0`、`feedback_ok=1`。
- 两轮累计角：左 `+14.90°`、右 `-14.99°`；相对基线 `+14.90°` / `-15.04°`（方向与前进约定一致：左正、右负）。
- 估算位移 `8.49 mm`。3 s 后复读，角度、位移逐位不变，`enabled=0`，主循环 tick 继续增长，确认已停住且未重复动作。
- 距离来自两轮编码器，不是外部尺量；本次只证明两轮都能使能、转动、到阈值停止和失能，不证明实际地面位移精度。

烧录前整片备份：`_flash_motor_test_20261117/before.bin`（512 KB）。恢复命令：

```bash
STM32_Programmer_CLI.exe -c port=SWD freq=200 -w _flash_motor_test_20261117/before.bin 0x08000000 -v -rst
```

## 历史待办（已被本文顶部当前状态覆盖）
1. **实车运动未验证**：板上是 RouteTest 固件但核心 halted，尚未复位。确认车按 `START_POSE_ID=2` 摆放、场地净空后复位，先观察围挡 UP、校零、朝中心转向和第一个观察点；这是下一步最大的实车风险。RouteTest 不是生产开局，不会执行推散决策。
2. **world 未接入主循环**：当前只完成模块、定位适配和主机测试；接入时必须遵守 `Pose_Step` 后再 `World_Step`，并每轮调用以推进过期状态。`pose_pending` 只能兜底短时顺序错误，不能替代固定调用顺序。接入后需重新测量 RAM（快照 1844 B）。
3. 实车测试按要求暂不做；路径/场界扫掠已完全舍弃。`route_host_check` 只证明理想运动学下八个观察点、八次整圈和终点可达，不是实车或碰撞结论。
4. 完整围取/运输/投放/解锁决策尚未实现。
5. 2026-11-16 已初始化 git（`main`，初始提交 `f19d2ae`），只提交源码/测试/文档，`build/`、`config_default*/`、`_before_*/`、`_flash_*/` 已忽略；不要擅自 push。交接前至少保留 `_before_newhwtest_20261116/`、`_before_world_merge_20261116/` 和 `_before_order_fix_20261116/` 中的备份。
