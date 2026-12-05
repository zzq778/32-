# 单轮零目标停止与 USART2 错误恢复（2026-11-17）

本页记录旧审计第 2、3 项的收口结果。两项都属于执行层，不改决策和开局流程。

## 单轮零目标显式停止

原行为：`BoardWheels_Set()` 只有两轮都为零时才发广播 `FE 98`；单轮为零时仍走广播 `F6 0 RPM`，部分 X42S 固件不把 `F6 0` 当可靠停止。

现行为：

- 每个轮子单独记录 `stop_mask` 位；
- 某轮目标从非零变成零时，只给该轮发单地址停止：
  `[addr, FE, 98, 0, 6B]`，期望 4 B 回包；
- 另一轮非零时，停止完成后只给该轮发单地址 `F6` 速度命令，
  不再广播包含 `F6 0 RPM` 的两轮帧；
- 两轮都为零时仍用一次广播停止两轮，减少总线事务；
- 停止命令超时或 USART2 错误时，最多补发两次；速度命令丢回包时也最多
  补发两次（Motion 的同一目标不会再次触发 `Set`）；超过后继续主循环，
  不阻塞、不进入终态；
- 使能/失能前仍先显式停止两轮。

## USART2 错误恢复统一

新增 `Core/comm/uart_error.c`，独占 `HAL_UART_ErrorCallback()`：

- `USART3`：调用 `comm_on_uart_error()`，只登记 DMA 重启请求，
  实际重启仍在 `comm_step()` 主循环上下文；
- `USART2`：调用 `BoardMotor_OnError()`，只置错误标志并清接收完成标志；
- `BoardWheels_Tick()` 在主循环用 `BoardMotor_TakeError()` 取走错误，
  调用 `BoardMotor_Cancel()` 结束当前事务；使能事务按失败处理并回到停止，
  停止事务按有界重试处理；
- `BoardMotor_Start()` 在开始新事务前清掉残留错误并 `HAL_UART_Abort()`，
  避免错误后 HAL 状态卡住；
- `BoardMotor_Cancel()` 同时清错误标志，超时和错误走同一条恢复路径。

## 验证

### 主机检查

`test/run_world_checks.py` 使用 TDM-GCC 4.9.2：

- O2：11/11 通过；
- O0：11/11 通过；
- `integration_wheels` 新增断言覆盖：
  - 左轮单独零目标 → 单地址 `FE 98`，随后右轮单地址 `F6`；
  - 右轮单独零目标 → 单地址 `FE 98`，随后左轮单地址 `F6`；
  - 两轮都零 → 广播停止；
  - 使能等待期间注入 USART2 错误 → 事务结束、报使能失败、回到停止；
  - 停止回包连续超时 → 有界补发两次后继续轮询。

### 实板一次性动作

构建：`build/WheelZeroTest`（`BUILD_WHEEL_ZERO_TEST=ON`），Flash 26288 B、
RAM 2344 B。生产 Debug 构建 Flash 53104 B（10.13%）、RAM 8456 B（6.45%）。

动作：

1. 上电先发一条版本查询（不运动），随即人工调用
   `HAL_UART_ErrorCallback(&huart2)`，验证统一回调置错、`BoardMotor_TakeError()`
   取到错误并 `Cancel` 恢复；
2. 两轮 15 mm/s 前进 250 ms；
3. 左轮目标置零，右轮保持 15 mm/s 400 ms；
4. 停止并失能，只执行一次。

热插拔读取（`mode=hotplug`，不触发复位）遥测：

| 字段 | 值 |
|---|---:|
| state | 4 = FINISH |
| stop_reason | 1 = PASS |
| enabled | 0 |
| enable_failed | 0 |
| feedback_ok | 1 |
| left_stop_delta | 1.30° ≈ 0.73 mm |
| right_move_delta | 8.98° ≈ 5.09 mm |
| error_injected | 1 |
| error_seen | 1 |

判据：左轮切换后 < 4°，右轮继续 > 5°。实测左轮基本停住，右轮继续转；
测试结束后 3 s 复读，基线和切换角不变，`enabled=0`，`error_seen=1`。

注意：`STM32_Programmer_CLI -c port=SWD` 默认会在连接时软件复位。
读取运行中遥测必须加 `mode=hotplug`，否则每次读取都会让一次性测试重新跑。

### 未做

- 没有在总线上人为制造真实的 USART2 帧错误、噪声或溢出；实板是用
  `HAL_UART_ErrorCallback(&huart2)` 直接走同一回调入口，验证置错和恢复。
  真实总线错误注入留待需要时再做。
- 没有做电机负载、闭环、舵机全行程测试。

## 当前板上状态

- 最后一次烧录：`build/WheelZeroTest/v1.0.elf`；
- 测试已结束，电机停止并失能；
- 生产 ELF 未烧录；
- 烧录前备份：`_flash_wheel_zero_20261117/before.bin`（512 KB）。

恢复备份：

```sh
STM32_Programmer_CLI.exe -c port=SWD freq=200 \
  -w _flash_wheel_zero_20261117/before.bin 0x08000000 -v -rst
```
