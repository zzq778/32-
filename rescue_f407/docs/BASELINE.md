# STM32F407 智能救援工程基线（2026-11-17）

> 作者：Claude Code
> 2026-11-17：一、二阶段存在未锁定定义，已回退。回退基线为 `fc19545`；原实现保存在 `stage12-hold`（`b6f491b`），未 push。
> 回退之后完成：驱动收口、场地单一配置、World 接入主循环、开局简化、运动限加速度、测试入口修正和一次 ≤3 cm 电机实车自检；未恢复任何决策代码。

## 当前基线

- 当前分支 `main`，审查起点 HEAD `da628a9`（以下实现提交包含 `323ff7a`）；回退基线仍是 `fc19545`。
- `Core/field` 已恢复并重写为单一配置源；`Core/decision` 仍不存在。`Core/world` 已接入主循环。
- `Core/startup` 新流程：`CALIBRATE → FACE_CENTER → GO_OBSERVATION → DONE`；到点受阻换下一个观察点继续，不设 BLOCKED 终态。旧的 `WAIT_VISION/GO_PUSH/FACE_PUSH/PUSH` 和 400 mm 固定推散已删除。
- `Core/motion` 在 20 ms 控制周期内做软件限加速度；到点/受阻/超时仍立即零速。
- 板上当前是 `BUILD_MOTOR_TEST` 固件，单次动作已完成并停止、失能；烧录前整片备份在 `_flash_motor_test_20261117/before.bin`。原 2026-11-16 halt 的 RouteTest 已被覆盖，可按备份恢复。

### 当前代码量

`Core + Board + Hardware` 的 `.c/.h` 共 **7521 行**；应用逻辑模块（comm/field/pose/world/motion/startup）**1518 行**。`Board` 和 `Hardware` 行数不变。`test` 目录增加 `field_host_check` 和开局/受阻用例。

### 完成度

不是只缺决策状态机。当前仍缺：Decision 状态机、八点搜索、围取选择、捕获、推散、投放/解锁、视觉延迟补偿；路径/场界扫掠完全舍弃。场地定义、World 接入、开局简化和运动限加速度已完成。驱动侧已实测两轮逐轮使能、约 8.5 mm 转动、到阈值停止和失能；实车整条路线、负载、转向和舵机全行程按要求暂不做。

## 范围和约定
只关注智能救援。裸机 HAL，主循环协作调用通信、板级驱动、定位、运动和开局；动作非阻塞。代码只实现当前真实需求，不引入 RTOS、动态内存、物块 ID 或全场地图。左电机地址 1、右电机地址 2；MPU6050 模块 +Y 朝车头、+X 朝右。视觉 230400 baud，USART3 循环 DMA；视觉 yaw 由视觉侧保证，32 端直接解算。改代码使用 Git，并检查基线、代码量和性能；写解释业务的中文注释。

## 当前开局
在 `Core/startup/startup.h` 修改 `START_POSE_ID`（1～8）；己方上/下侧在 `Core/field/field_config.h` 的 `FIELD_OWN_SIDE`。场地、四个 300×300 子区、8 个半径 600 mm 观察点、四个子区停靠点也在 `field_config`。上电围挡升起，车静止约 3 秒用 IMU 样本求零偏；朝场地中心转向（1.2 rad/s），随后以 200 mm/s 到出生点最近的观察点。`Motion_Point` 自行校正到点方向。没有视觉等待，也没有固定推散。

到点受阻时换下一个观察点继续，遍历完继续轮转；朝中心受阻则直接进入观察点动作。开局只在到达观察点时置 `DONE`，不把 `MOTION_BLOCKED` 当成 STOP 终态。

## 当前模块边界
`Core/comm` 只收帧、验协议、发布最新视觉帧；`Core/field` 提供场地/子区/观察点/投放点单一配置；`Core/pose` 消费 IMU、左右轮和己方安置区视觉帧；`Core/world` 把最新帧转成场地坐标快照并维护 500 ms 过期；`Core/motion` 消费位姿并给 `Board/board_wheels` 速度目标；`Core/startup` 下发开局动作；`Board` 和 `Hardware/servo` 操作硬件。主循环顺序：通信、轮驱动、IMU、OLED、围挡、定位、World、运动、开局。

## 已知未完成
正式围取选择、搜索/运输/投放/解锁决策尚未写。`Startup_Done()` 只是开局结束，并不表示规则上的解锁已完成。开局路径不跨减速带，`Startup_Bumps()` 固定为 0，减速带几何/`Pose_OpeningDistance` 暂不接。路径/场界扫掠完全舍弃，开局不考虑越界。视觉延迟补偿（`VISION_DELAY_S=0.2`）尚未实现；相机外参见 `docs/CAMERA_EXTRINSICS.md`，按当前协议由视觉端补偿车体系。左舵机 UP 脉宽仍未定（`app_config.h` 当前 1304，注释记录 304 偏高）。单轮零目标显式停止、USART2 错误恢复统一、电机负载/闭环/舵机全行程均按要求暂缓；实车测试不计入当前缺口。

## 资源与验证
通信最大 32 目标、视觉约 15 目标 6 Hz；F407 每轮仅处理固定上限的 DMA 字节，无动态内存。现有主机检查 11 个可执行程序全部 PASS（`field`、`startup` 新增受阻续跑用例），覆盖通信长空闲和最大帧、电机命令/反馈、定位与转向、场地几何、World 时序、开局和路线仿真。ARM Debug 当前 Flash `51680 B (9.86%)`、RAM `8448 B (6.45%)`。无实车验证时不能宣称上车通过；实车测试按要求暂不做。
