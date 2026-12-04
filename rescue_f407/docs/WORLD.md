# 最新帧世界模型（2026-11-16）

## 当前状态（2026-11-17 审核校正）

World 已接入生产主循环：Startup_Init 后用 Pose_GetOwnZones 初始化，运行时在 Pose_Step 后、Motion_Tick 前每轮执行 World_Step。生产与测试入口由 CMake 开关选择，不需要复制 main.c。当前状态以 BASELINE.md 和实际构建参数为准。

下文 2026-11-16 的“未接入 / 临时替换 main / 无 git / 10 个测试 / 旧 RAM”属于历史验收记录，不能作为当前操作步骤；当前主机检查为 11 个程序。

## 历史：范围与调用
新增Core/world/world.c/.h，仅整理最新视觉帧，不分配动态内存、不维护ID、不判断围取、不下发电机命令。开局简判、救援状态机和规则解锁未改。

当前工程 `main.c` 仍是生产入口，HwTest 入口单独放在 `test/main_hw_test.c`。本轮只把 world 加入 CMake 源列表并提供定位适配接口，尚未接入正式救援主循环。本次合并只取 world、pose 适配、world 测试和文档；当前工程的 IMU I2C 修复、电机 `FE 98` 显式停止、生产 main 和 HwTest 入口均保留。后续正式入口在 `Startup_Init` 完成后初始化：

```c
Pose own_zones[2];
Pose_GetOwnZones(own_zones);
World_Init(own_zones);
```

每轮严格按comm_step → 驱动反馈 → Pose_Step → World_Step → Motion_Tick → 当前唯一动作决策者执行。World_Step(now, comm_frame())必须在Pose_Step后运行。定位和world共用Startup已经传入Pose_Init的安置区配置，不另复制上下侧坐标。

## 坐标合同

- 协议目标x/y为车体定位原点的毫米坐标，X向前、Y向左；yaw为相对车体的逆时针角，单位0.01度。Jetson须已完成相机到车体的外参补偿。仓库没有Jetson端代码，本轮验证的是32端协议解释与内部传递。
- Pose和world内部长度为毫米、角度为弧度；场地中心原点，场地X正向为零航向，逆时针正。角度用remainderf归一化，±π均表达同一方向。
- field位置 = reference位置 + R(reference航向) × body位置；field航向 = reference航向 + body相对航向。提供BodyToField和FieldToBody互逆接口。
- reference来自本帧rx_ms对应的历史位姿，包含同帧地标纠偏。不是读取处理时刻的Pose_Get来替代旧帧位姿。Pose同步修正历史，防止后续帧继续使用纠偏前基准。
- rx_ms是通信发布时间，不是相机曝光时间。历史按现有定位逻辑取不晚于发布时刻的最近记录，没有对应历史则WORLD_NO_POSE，不伪造场地坐标。
- Motion_Point接收field.x_mm/field.y_mm；Motion_Turn接收remainderf(目标场地航向-Pose_Get().theta_rad,2π)，不能直接传目标绝对航向。
- 车体坐标属于该帧发布时刻，车移动后不得当成当前车体观测。快照只读，指针与下标不作为跨帧身份；动作目标由后续决策复制并复核。

## 生命周期

0普通/1核心/2伤员/3危险进入blocks；4/6物资区、5/7伤员区进入zones。保留危险块及区域原始类别，不推断颜色。own_zones[0/1]始终表示固定己方物资/伤员区。

通信初始化generation=0表示尚无帧；一旦开始收帧，generation回绕至0仍可识别。每个新帧整体替换观测，无目标正常帧为READY且数量为0；故障count=0xFF、非法数量/类别为FAULT且数量清零。没有位姿为NO_POSE。

READY帧年龄达到500ms转STALE；即使没有新帧也每轮检查。uint32相减适配HAL tick回绕（调度周期须小于一个tick完整周期）。只有READY状态允许发起新选择。STALE保留旧快照供诊断，禁止用于新动作；故障也不当成空场。相同帧不重复变换。结构有效但定位参考尚未建立时，World_Step保留同一帧并在后续调用重试；Pose_Step处理同一帧后即可发布。这样即使调用顺序短暂写反，也不会把新帧永久消费成NO_POSE；正式主循环仍应保持Pose_Step在前。

## 验证复现

主机：

```powershell
python test/run_world_checks.py --cc D:/DEV/Dev-Cpp/MinGW64/bin/gcc.exe
```

新增world_host_check.c：四向基向量、361组任意航向逆变换、角度单位和归一化、真实Pose纠偏、延迟帧、过期、故障、空帧、32目标、非法类别/数量、tick/帧号回绕、上下侧区域配置、极限int16地标距离、真实World→Motion轮速方向。驱动仅模拟反馈和输出，不模拟坐标算法。

新增world_wire_check.c：独立组装CRC和小端负数线上字节，经过真实comm解析、Pose和World，验证负毫米、负百分之一度、目标类别和场地投影。

新增route_host_check.c：从真实Startup出生位姿出发，朝场地中心转，到最近的600mm观察点，再按圆周顺序走完全部八个观察点；每点原地转一整圈，最后到红色（上侧）安置区中轴线前方100mm。测试用真实Pose/Motion和模拟IMU/轮速反馈，验证八个点各访问一次、八次整圈、终点轮轴与前缘位置。终点前缘名义为y=1350-100=1250，轮轴名义y=1160.90；主机实测前缘(2.20,1243.18)，即y方向差约6.8mm，落在Motion的7mm到点容差和0.03rad转向容差内。这是主机路线仿真，不是实车精度结论。

新测试使用-Wall -Wextra -Werror；另回归定位运动、开局、动作、通信、轮驱动和路线，共10个测试程序全部通过。基线旧测试仅屏蔽旧编译器对聚合零初始化的两类诊断，新测试不屏蔽。

交叉构建（当前工程；`BUILD_HW_TEST=ON` 只做编译链接检查，不改变生产 main）：

```powershell
cmake -S . -B build/WorldDebug -G Ninja '-DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake' '-DCMAKE_MAKE_PROGRAM=C:/Users/ASUS/cubecli/STM32CubeCLT_1.22.0/Ninja/bin/ninja.exe' -DCMAKE_BUILD_TYPE=Debug -DBUILD_HW_TEST=ON
cmake --build build/WorldDebug
```

生产与 `BUILD_HW_TEST=ON` 的 ARM 构建均编译链接通过；这不代表 world 已进入主循环运行。当前生产 `main.c` 不包含 `test_new_hw.h`；`BUILD_HW_TEST=ON` 只编译 `test/test_new_hw.c`，HwTest 入口通过临时替换 main 使用。

world 生产 C 为 60 行；ARM 对象中快照占 1844 字节（另有 received 标记）；定位参考新增状态另计。当前未调用 world，链接器可裁去；启用后的 RAM 需重新测量。

当前工程没有 .git 元数据，未创建提交。尚未上板测试；视觉外参、曝光延迟与实车误差需要 Jetson 和实车共同验证。


## 补充验收（2026-11-16）

本轮仅新增/增强测试与文档，未修改world、定位或其他生产逻辑，未进入围取/推散选择阶段。

新增world_stress_check.c，固定种子xorshift可复现：

- 100000组随机车姿/目标，与独立double计算的投影比较，并验证逆变换；位置范围覆盖int16全范围，允许float舍入误差，前向位置误差阈值0.025mm、往返0.035mm。
- 全部65536个int16 yaw值，与double百分之一度换弧度结果比较（按圆周差判定）。
- 全部256个count字节、256个type字节；覆盖全物块/全区域最大容量及非法帧整帧拒绝。
- 20000轮混合类别帧，检查数量、顺序、原始坐标、同帧参考、独立投影及499/500ms过期边界。

新增world_timing_check.c：真实Pose配模拟编码器/IMU输入，检查车前进后延迟帧仍用旧参考；帧号与时间双重匹配；同帧不随车移动重投影；历史超过32轮淘汰后NO_POSE；新帧恢复；地标重复帧不重复纠偏；陀螺仪正转坐标方向；校准/历史查询跨tick回绕、rx_ms=0有效帧。

新增run_world_mutations.py：只修改build/world-mutations内临时源码，将旋转符号、角度倍率、过期边界、发布时刻位姿替换为当前位姿、历史纠偏时间条件分别故意写错。5种错误均被断言抓住，不能用编译失败冒充检测成功。各错误断言输出保存为该目录下同名txt。

最终验证矩阵：

| 配置 | 结果 |
| --- | --- |
| 原MinGW GCC，O2，严格警告 | 10/10通过 |
| MinGW GCC 11.2，O0，未定义行为陷阱 | 10/10通过 |
| MinGW GCC 11.2，O3，未定义行为陷阱 | 10/10通过 |
| GCC 11.2 -fanalyzer，world/pose实际编译 | 无诊断 |
| Cortex-M4 Debug/Release，BUILD_HW_TEST=ON | 均编译链接通过 |
| 5种临时故障注入 | 5/5被断言检出 |

宿主工具链没有libubsan，改用-fsanitize=undefined -fsanitize-undefined-trap-on-error实际执行，出现受检测的未定义行为即陷阱终止；这不是AddressSanitizer，未声称完成其内存检测。

复现附加检查：

```powershell
python test/run_world_checks.py --cc D:/OPENMV/share/qtcreator/stedgeai/Utilities/windows/mingw64/bin/gcc.exe --optimization O0 --ubtrap
python test/run_world_checks.py --cc D:/OPENMV/share/qtcreator/stedgeai/Utilities/windows/mingw64/bin/gcc.exe --optimization O3 --ubtrap
python test/run_world_mutations.py --cc D:/DEV/Dev-Cpp/MinGW64/bin/gcc.exe
```

日志位于build/world-host/results.txt、results-ubtrap-o0.txt、results-ubtrap-o3.txt、firmware-debug.txt、firmware-release.txt。

本轮未发现新增生产代码缺陷。结论只覆盖已定义协议、内部坐标合同和测试输入范围；没有新增实车证据，相机外参、曝光延迟、轮滑和机械动作误差仍按实车验收。当前硬件自检入口保持不变，正式救援主循环接入仍是后续阶段。

## 2026-11-16 顺序容错与历史纠偏收紧

- `world.c` 增加 `pose_pending`：结构有效但 `Pose_VisionReference()` 尚未成功时，不丢弃该帧；同一 generation 下一轮重试。先调 `World_Step`、后调 `Pose_Step` 的同一帧会先报 `NO_POSE`，下一轮补发布为 `READY`。非法 count/type 仍直接 `FAULT`，不重试。
- `pose.c` 的地标纠偏只改写 `history[i].ms >= vision->rx_ms` 的历史，并用有符号差处理 tick 回绕；更早的位姿不再被后验修正追溯改写。`frame_reference` 和 `current` 仍按原逻辑纠偏。
- `world_host_check.c` 增加两个回归：先 `World_Step` 再 `Pose_Step` 的同帧恢复；以及地标纠偏后用一个更旧的 `rx_ms` 新帧检查旧历史保持原值。
- 当前生产构建（world 仍未接入 main，链接器可裁掉静态快照）：Debug Flash 50396 B / RAM 6512 B；Release Flash 30840 B / RAM 6504 B。`route_host_check.c` 只存在于主机测试，不进入固件。
