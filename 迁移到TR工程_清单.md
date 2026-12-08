# 迁移清单：把我们工程的功能搬到 TR 工程（dm_demo）

> 目标工程（TR，板子上已验证达妙可正常使能/运动）：
> `C:\Users\CBC\Desktop\27RC\2027rc_project\TR\2027rc_project\2027rc_project\2027rc_project\dm_demo`
>
> 源工程（我们，底盘/3508/宇树/P630 都调过）：
> `C:\Users\CBC\Desktop\27RC\2027rc_project\dm_demo`

## 0. 已经完成（文件已拷到 TR 工程，尚未加入 Keil 工程）

| 文件 | 位置 | 说明 |
| --- | --- | --- |
| `DJI_C610.c/.h` | `TR\bsp\uper\` | M2006(C610/P630) 角度环驱动（TR 原本没有）|
| `gyro_HI14485.c/.h` | `TR\bsp\chassis\` | HI14-485 陀螺仪驱动（TR 用的是 CAN 版）|

## 1. 阶段一：CAN2 六路 3508 角度环（最高优先级）

### 1.1 新建 `TR\app\arm3508.c` / `arm3508.h`

从我们的 `app\fdcan_it.c` 中提取以下内容（整段搬，改一下 include 即可）：

| 内容 | 在我们文件里的搜索关键字 |
| --- | --- |
| 宏：`ARM3508_NUM`、`ARM_TRAJ_VMAX/ACC/DT`、`ARM3508_TEST_MODE`、`ARM_POS_1_HIGH`…`ARM_POS_6_HIGH` | `CAN2：6 路 3508 角度环（id 1~6，参数参考` 段落 |
| 全局：`DJI_C620_HandleTypeDef arm3508[ARM3508_NUM]`、`s_traj[]` | 同上 |
| 函数：`Arm3508_Init / LatchTargets / TrajUpdate / SetAngle(Rad/Deg) / GetAngle / SetZero / TrapezoidMove(Deg) / TrapFollowDeg / IsMoving / GetPlanVel / TestSweep` | `^void Arm3508_Init` 起的整段 |
| 函数：`ARM_SwitchEdge` | `static uint8_t ARM_SwitchEdge` |
| 任务：`App_Arm3508`（含 CH[7]/CH[8]/CH[11] 三组两档逻辑 + 0x200/0x1FF 发送）| `^void App_Arm3508` |

`arm3508.h` 导出：`ARM3508_NUM`、`extern arm3508[]`、上面所有 `Arm3508_*` 函数、`void App_Arm3508(void*)`。

### 1.2 TR 侧接线（只改 3 处）

| 文件 | 位置 | 加什么 |
| --- | --- | --- |
| `TR\app\fdcan_it.c` | `HAL_FDCAN_RxFifo0Callback` 的 **CAN2 分支**（`hfdcan == &hfdcan2`）| `Arm3508_RxParse(&rx_header, rx_data);`（内部循环 6 次 `DJI_C620_GetFeedback`）|
| `TR\app\fdcan_it.c` | `Chassis_C620_Init()` 末尾 | `Arm3508_Init();` |
| `TR\Core\Src\freertos.c` | `MX_FREERTOS_Init` 的 `USER CODE BEGIN RTOS_THREADS` | `osThreadNew(App_Arm3508, NULL, &FDCAN_attributes);`（10ms 由任务内部 osDelay 决定）|
| `TR\MDK-ARM\R1.uvprojx` | `app` 分组 | 加 `arm3508.c`（FileType 1）|

### 1.3 ⚠️ 注意

- **CAN2 现在挂着达妙**（TR 的 `suction.c` 用 `&hfdcan2`）→ 3508 的 0x200/0x1FF 与达妙的 0x101/0x001 帧 ID 不冲突 ✓，但 **6×3508 每颗 1kHz 反馈会加重 CAN2 负载** → 若达妙开始出现丢帧，把达妙挪到 CAN3（TR 的 `suction.c` 里 `&hfdcan2` 改 `&hfdcan3`，并确认 CAN3 位定时与其电机一致）
- 三者共用 `CH[8]`：TR 底盘快慢档 = CH[8]，我们 3508 第 1 组也用它 → 二选一或换通道

## 2. 阶段二：宇树 GO ×3（485，ID 0/1/2）

### 2.1 新建 `TR\app\unitree_joints.c` / `.h`

从我们 `app\fdcan_it.c` 提取：

| 内容 | 搜索关键字 |
| --- | --- |
| 宏：`UNITREE_JOINT_NUM/RATIO/KP/KD/ZERO_AT_BOOT`、`UNITREE_POS_A0/A1/B0/B1`、`UNITREE_SEL_CH` | `达妙 DM4310` 段落上方的 `宇树 GO-M8010-6 关节` 注释段 |
| 全局：`g_go_joint[]`、`g_go_kp[]`、`g_go_kd[]`、`s_go_zeroed[]`、`g_unitree_joint_target[]`、`s_go_id[]` | 同上 |
| 函数：`Unitree_SetJointPos / GetJointPos / SetGains` | `^void Unitree_SetJointPos` 起 |
| 任务：`App_Unitree`（三颗顺序收发 + CH[9] A/B 选位）| `^void App_Unitree` |

依赖：`TR\bsp\uper\Unitree_GO.c/.h` ✓ 已存在；485 口是 `UNITREE_GO_485_UART`（我们用的是 USART3，需确认 TR 工程里对应的是哪路 485，改宏即可）。

### 2.2 TR 侧接线

| 文件 | 加什么 |
| --- | --- |
| `freertos.c` | `osThreadNew(App_Unitree, NULL, &Unitree_attributes)`（任务内部 13ms）|
| `main.c` | 无需（`Unitree_GO_Init` 在任务里做）|
| uvprojx | 加 `unitree_joints.c` |

## 3. 阶段三：P630 / M2006 角度环（CH[1]）

### 3.1 新建 `TR\app\p630.c` / `.h`

从我们 `app\fdcan_it.c` 提取：

| 内容 | 搜索关键字 |
| --- | --- |
| 宏：`P630_ENABLE/NUM/CH/ID_BASE/ANGLE_MAX_DEG/CURRENT_MAX_A/DIR1/DIR2`、`CHASSIS_WHEEL_ENABLE` | `================= CAN1：两颗 P630` |
| 全局：`p630[2]`、`s_p630_grp[4]`、`s_p630_dir[]` | 同上 |
| 函数：`App_P630_Init()`（含 `DJI_C620_AngleModeInit` + `SetDir` + `SetCurrentMaxAmp`）、`App_P630_Step()`（10ms：`SBUS_Axis(CH[1])` → 目标角度 → 角度环 → `SendCurrent5_8`）| `App_SBUS_Chassis` 里的 `#if P630_ENABLE` 块 |

### 3.2 TR 侧接线

| 文件 | 加什么 |
| --- | --- |
| `fdcan_it.c` | CAN1 分支加 `DJI_C610`/`DJI_C620_GetFeedback(&p630[k], ...)`；`Chassis_C620_Init` 里加 `App_P630_Init()` |
| `freertos.c` | 加 10ms 任务调用 `App_P630_Step()`（可并入 `App_Arm3508` 的 10ms 循环）|
| uvprojx | 加 `p630.c`、`DJI_C610.c` |

## 4. 阶段四（可选）：HI14-485 陀螺仪 + yaw 锁头

| 内容 | 说明 |
| --- | --- |
| `gyro_HI14485.c/.h` | 已拷到 `TR\bsp\chassis\` ✓ |
| `App_Gyro485` 任务 + `hi14`/`MINS500_data` | 从我们 `app\usart_it.c`（`HI14485_Init` + DMA/IDLE 接收）和 `chassis_control.c` 提取 |
| yaw 环参数 | 我们 `chassis.c` 的 `pid_w`（kp=4.0、ki=0、kd=0、死区 0.003491、`YAW_RATE_KD=0.5`）|

⚠️ 先确认 TR 的 `imu_modbus.c` 是不是同一颗 485 IMU —— 如果是，直接用它，不用搬我们的 ✓。

## 5. 验证顺序（每阶段单独编译+上板）

| 阶段 | 验证方法 | 通过标准 |
| --- | --- | --- |
| 1 | 拨 CH[7]/CH[11] | CAN2 的 3508 平滑转到 400°/-400°，CH[8] 那组到 -75° |
| 2 | 拨 CH[9] | 宇树 0 号到 1.0 rad、1 号到 -0.55 rad（低位回 0）|
| 3 | 拨 CH[1] | 两颗 P630 转到 ±90°（一正一反）|
| 达妙 | 保持 TR 原有 | 仍然能正常使能（关键基线，不能破坏）|

## 6. 优先级建议

如果时间紧：**阶段 1 > 达妙基线 > 阶段 2 > 阶段 3 > 阶段 4**
（阶段 1 是机械臂主力；达妙是刚验证通过的，别动它）
