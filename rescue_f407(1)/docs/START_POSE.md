# 开局位姿：8 选 1（2026-11-17）

比赛开局位姿是 8 个场边点随机抽取。`Core/startup/startup.c` 的 `starts[]`
保存 8 个位姿；`START_POSE_ID` 只是编译期默认值（当前 2）。

## 8 个位姿

坐标单位为 mm，角度为场地坐标系弧度；车体边沿距场界约 100 mm。

| 编号 | x | y | theta | 位置 |
|---:|---:|---:|---:|---|
| 1 | −1270.3 | +1301.5 | 0 | 上侧左 |
| 2 | −1301.5 | +1270.3 | −π/2 | 上侧左上 |
| 3 | +1270.3 | +1301.5 | π | 上侧右 |
| 4 | +1301.5 | +1270.3 | −π/2 | 上侧右上 |
| 5 | −1270.3 | −1301.5 | 0 | 下侧左 |
| 6 | −1301.5 | −1270.3 | +π/2 | 下侧左下 |
| 7 | +1270.3 | −1301.5 | π | 下侧右 |
| 8 | +1301.5 | −1270.3 | +π/2 | 下侧右下 |

默认 2 号是上侧/红侧；默认己方放置区是蓝色下侧，两者互相独立。

## 赛前改法

只改 `Core/startup/startup.c` 里这一行：

```c
uint8_t g_start_pose_id = 6U;   /* 抽到几号就写几，范围 1..8 */
```

或者在任何 `Startup_Init()` 之前调用：

```c
Startup_SetPoseId(6U);
```

`Startup_Init()` 会读取 `g_start_pose_id`，越界值回退到 `START_POSE_ID`。
**初始化之后再改不会改变已经建立的 Pose，只会在下一次 `Startup_Init()` 生效。**

## 当前限制

这是“代码/编译期选择”，不是现场拨码或串口菜单。若以后要赛前不重编译、
通过拨码/OLED/串口选择，需要再加一个启动输入源；位姿表和 `Startup_SetPoseId()`
接口可以直接复用。

## 放置区颜色

放置区颜色同样改成运行时可改，默认仍是蓝色（下侧）：

```c
/* Core/field/field_config.c */
uint8_t g_field_own_side = FIELD_OWN_SIDE;  /* FIELD_SIDE_BLUE 或 FIELD_SIDE_RED */
```

或在 `Field_Init()` / `Startup_Init()` 之前调用：

```c
Field_SetOwnSide(FIELD_SIDE_RED);
```

`Startup_Init()` 会读取 `g_field_own_side` 并传给 `Field_Init()`；`Field_Init()`
会同步全局值并让 `Field_GetOwnSide()` 返回同一侧。初始化之后再改只会影响
下一次 `Field_Init()`，不会改变已经传给 `Pose_Init()` 的己方区域。
