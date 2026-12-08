# ODrive + 枭鹰 EA60 舵轮接入说明

本目录和 `bsp/uper/odrive.*` 是"用 MKS ODrive MINI 驱动 EA60（6215 / 170KV / 6S）做舵轮"的配套代码与配置脚本。

## 0. 结论

- **ODrive 固件通常不用改**（普通外转子无刷电机，标准 FOC 就能驱动）。
  唯一例外：AS5047P 装在减速后的轮轴上（不在电机轴上），见 2.1。
- 真正要准备的是三件事：
  1. 编码器（EA60 出厂没有；轮向要做低速/零速控制就必须有）；
  2. ODrive 参数（`ea60_swerve_config.py` 一把配完，存 NVM，不用重新编译）；
  3. STM32 侧 CAN 驱动（本仓库已加）。

### 0.1 odrivetool 在哪 / 怎么装

ODrive 的 python 工具就在商家给的源码里，不用另找：

```
C:\Users\CBC\Desktop\27RC\MKS-ODrive\Firmware\MKS ODrive MINI\ODriveMINI-fw-v0.5.1-20250326\ODriveMINI-fw-v0.5.1-20250326\tools\
    odrivetool        <- 命令行本体（python 脚本）
    odrivetool.bat    <- Windows 入口（内部调 ipython）
    odrive\           <- 依赖的 python 包（0.5.1，和固件匹配）
```

装依赖（一台电脑一次）：

```powershell
cd "C:\Users\CBC\Desktop\27RC\MKS-ODrive\Firmware\MKS ODrive MINI\ODriveMINI-fw-v0.5.1-20250326\ODriveMINI-fw-v0.5.1-20250326\tools"
python -m pip install ipython pyusb pyserial requests intelhex matplotlib monotonic appdirs pywin32
```

然后两种用法：

```powershell
# A. 直接跑仓库里的脚本（不用安装 python 包）
python "<上面那个 tools 目录>\odrivetool" shell
python "<上面那个 tools 目录>\odrivetool" dfu "C:\Users\CBC\Desktop\27RC\MKS-ODrive\Firmware\MKS ODrive MINI\MKS_ODrive_MINI_0_5_1_20250326.hex"

# B. 设环境变量后，本目录的脚本就能直接 import odrive
set ODRIVE_TOOLS=<上面那个 tools 目录>
python single_motor_test.py --axis 0 --pole-pairs 14 --current-lim 20
```

注意：

- Windows 第一次连板子要先用 **Zadig** 给 ODrive 装 **libusb-win32** 驱动，否则报 "no device found"；
- 不要用 `pip install odrive`（PyPI 上的版本不一定是 0.5.1，可能连不上这版固件）；
- `odrivetool` 常用子命令：`shell`（交互）、`dfu <hex>`（刷固件）、`backup-config` / `restore-config`、`--serial-number` 选板子。
## 1. 选型核算（6S / 170KV）

| 项 | 计算 | 结果 |
| --- | --- | --- |
| 空载转速 | 170 rpm/V × 22.2 V | ≈ 3774 rpm ≈ 63 turn/s |
| 轮速（R=10、r=75 mm） | 3774/10/60 × 2π × 0.075 | ≈ 2.96 m/s |
| 电机侧扭矩 | Kt = 8.27/170 ≈ 0.0486 Nm/A，30 A | ≈ 1.46 Nm |
| 输出侧扭矩（R=10） | 1.46 × 10 | ≈ 14.6 Nm（轮上 ≈ 195 N） |

结论：
- **必须带减速箱**（建议 R ≈ 8~15），直驱轮速会到 20 m/s 以上，扭矩也不够。
- 极对数：EA60 6215 常见 24N28P = **14 对极**，务必和厂家参数核对；
  写错的典型现象是换相抖动、电流大、闭环保不住。

## 2. 编码器（关键，必须先定）

EA60 不带编码器，ODrive 没有反馈就很难做低速/零速的速度控制（轮向也一样）。要求：

- 编码器优先装**电机轴**（减速前）。
  原因：v0.5.x 的 SPI 绝对值编码器 `cpr` 必须等于芯片分辨率（AS5047P = 16384），
  不能靠把 cpr 除以减速比来"装到输出端"（详见 2.1）。
- 轮是直驱（1:1）时，AS5047P 直接装在轮上就等于装在电机轴上，可以直接用。
- 推荐：AS5047P（SPI 绝对值），上电就有绝对角度，速度环和里程计都方便。
  备选：增量 ABZ、霍尔（固件都支持）。
- 轮向不需要"找零"：速度环直接给目标，轮角度从 `pos_estimate` 读。

### 2.1 AS5047P 装在轮上（输出侧）能不能用？

看轮和电机之间有没有减速：

| 结构 | 能否直接用 | 说明 |
| --- | --- | --- |
| 轮直接装在电机转子上（1:1） | 能 | 这时"轮上"就是"电机轴"，`cpr = 16384` 配好即可 |
| 电机 -> 减速箱/同步带 -> 轮，编码器在轮轴 | **不能** | v0.5.x 的 abs SPI 编码器把 14 bit 原始值直接当 count 用（`encoder.cpp` 的 `abs_spi_cb()` 里 `pos_abs_ = rawVal & 0x3fff`），`cpr` 必须等于 16384；改成 16384/R 会让角度增量算错，标定会报 `ERROR_CPR_POLEPAIRS_MISMATCH` |

有减速时的三种做法：

1. **把 AS5047P 挪到电机轴**（推荐，零改固件）：ODrive 用电机角度做换相，
   轮角度 = 电机角度 / R，在 STM32 里换算。
2. **改固件做比例换算**：在 `abs_spi_cb()` 里把原始计数按减速比缩放（约 10 行），
   `cpr` 仍是 16384。代价是电机每转的分辨率降到 16384/R（R=10 时约 1638 counts/rev），
   换相角量化变粗、低速可能有纹波；要走这条路可以改。
3. **双编码器**：电机轴再加一个增量/霍尔给 ODrive 换相，AS5047P 留在轮上给主控量轮角度
   （v3.6 只有一个编码器接口，需要两个器件）。

## 3. 接线与总线

- CAN：**1 Mbps 经典帧**（与 `Core/Src/fdcan.c` 里 FDCAN2 = 120MHz/(3×40) 一致）。
  线两端各 120 Ω 终端电阻，所有节点共地；CAN_H/CAN_L 双绞。
- 电源：6S 电池接 ODrive VIN（板子 12~56 V），大电流线要粗，先接动力再接信号。
- 刹车电阻：没装就把 `brake_resistance` 设为 0（脚本默认如此）。
- 编码器 SPI/ABZ/霍尔的引脚要和 `--encoder` 参数、ODrive 板子丝印一致。

## 4. Node ID 规划（当前方案：EA60 只做轮向）

舵向仍走原来的 C620/舵机，EA60 只做轮向；一块 ODrive MINI 的两个轴各带一个轮向电机：

| 模块 | 轮向 node | 所在 ODrive |
| --- | --- | --- |
| 左前 | 1 | 板 A axis0 |
| 右前 | 2 | 板 A axis1 |
| 右后 | 3 | 板 B axis0 |
| 左后 | 4 | 板 B axis1 |

注意：同一 ODrive 板上的两个轴 node id 不能相同（固件会报 `DUPLICATE_CAN_IDS`）；
4 个轴挂 1 Mbps 总线时负载约 8%，很轻松。node 号可以改，只要不重号。

## 5. 单电机台架测试（先做这个）

台架：一块 ODrive MINI + EA60 空载 + 6S 电源（限流电源最好）+ USB，
**轮子/同步带/螺旋桨全部拆掉**。

```bash
# 1) 电机标定 + 无感转动（不依赖编码器，先确认电机会转）
python single_motor_test.py --axis 0 --pole-pairs 14 --current-lim 20

# 2) 装好编码器之后再做编码器标定 + 闭环速度测试
python single_motor_test.py --axis 0 --stage encoder --encoder abs --cs-gpio 1
```

脚本依次做：写参数 -> 电机标定（打印 R/L）-> 无感升速到目标转速 -> 采样 vel/Iq/Vbus -> 停机。

判断标准：

- 能稳定升速、Iq 空载只有几 A、没有报错；
- 手转电机一圈，`pos_estimate` 应该正好走 ±1 turn。如果只走 1/R turn，说明编码器在输出侧（见 2.1）；
- 转向反了改 `motor.config.direction` 的符号。

无感启动的切换转速默认 800 电角度 rad/s（14 对极约 545 rpm）。如果起不来，先调大 `--ramp-vel`。
## 6. 配置 ODrive（用 USB，一块一块来）

```bash
pip install odrive          # Windows 还需要 libusb 驱动（Zadig）

# 一块板两个轮向轴（node0=1, node1=2），AS5047P 在电机轴/直驱轮上
python ea60_swerve_config.py --node0 1 --node1 2 --encoder abs --cs-gpio 1 --calibrate
```

参数含义见脚本头部注释。要点：

- `--calibrate` 会让电机按 `encoder.config.calib_scan_distance` 转约 0.6 圈，
  **装减速箱/轮子之前做，或者把输出端架空**。
- 标定通过后脚本会写 `pre_calibrated = True` 并 `save_configuration()`，
  以后上电不再重复标定。
- 单个参数微调也可以直接 `odrivetool`：`odrv0.axis0.controller.config.vel_gain` 等。

## 7. 上车流程（轮向）

1. 上电，ODrive 自检（已标定则直接进 IDLE）。
2. STM32 发 `0x007 = 8`（CLOSED_LOOP_CONTROL）请求闭环。
3. 速度指令：`ODrive_Wheel_SetLinear(&wheel, mps)`，内部换成电机 turn/s。
4. 反馈：每 1 ms 调一次 `ODrive_FeedbackCycle()`（4 轴轮询，每轴约 250 Hz），
   用 `ODrive_Axis_Online(&axis, 50)` 判断链路是否正常。

轮向不需要"找零"：速度环直接给目标。AS5047P 装轮上时 `pos_estimate` 就是轮角度，
需要里程计时可以用 `ODrive_Wheel_GetLinear()` 积分。

舵向仍按原方案（C620/舵机 + `Steer_Homing_FSM`）。以后舵向也换 ODrive，再用
`ODrive_Swerve_t` 那一套（带找零和角度换算）。

## 8. 集成到工程

已完成的改动：

- 新增 `dm_demo/bsp/uper/odrive.c`、`odrive.h`（CAN Simple 协议 + 舵轮换算）；
- `dm_demo/app/fdcan_it.c`：`#include "odrive.h"`，并在 `hfdcan2` 接收分支加了
  `ODrive_RxProcess(hfdcan, &rx_header, rx_data);`（一行，按 node id 分发）；
- `dm_demo/MDK-ARM/R1.uvprojx`：`bsp_upper` 组里加了 `odrive.c`。

还需要你自己加两处（涉及你的任务划分，没替你改）：

1）初始化（在 `My_Init` 或某个任务里，必须先启动总线）：

```c
static ODrive_Wheel_t s_wheel[4];

FDCAN_Init(&hfdcan2);                       /* 启动 FDCAN2（1Mbps，R1.ioc 已配好） */

/* 参数：node id、电机:轮 减速比（直驱填 1.0）、轮半径 m */
ODrive_Wheel_Init(&s_wheel[0], &hfdcan2, 1, 1.0f, 0.075f);   /* 左前 */
ODrive_Wheel_Init(&s_wheel[1], &hfdcan2, 2, 1.0f, 0.075f);   /* 右前 */
ODrive_Wheel_Init(&s_wheel[2], &hfdcan2, 3, 1.0f, 0.075f);   /* 右后 */
ODrive_Wheel_Init(&s_wheel[3], &hfdcan2, 4, 1.0f, 0.075f);   /* 左后 */

s_wheel[0].direction = 1.0f;   /* 轮子转反了改 -1 */
```

2）反馈轮询任务（`Core/Src/freertos.c` 里 `osThreadNew` 加一行）：

```c
static void ODrive_Task(void *argument)
{
    for (;;)
    {
        ODrive_FeedbackCycle();             /* 每次给下一个轴发 0x009 RTR */
        osDelay(1);                         /* 1kHz：4 轴时每轴约 250Hz 反馈 */
    }
}

osThreadNew(ODrive_Task, NULL, &FDCAN_attributes);
```

如果 ODrive 挂在别的 FDCAN 上，把 `fdcan_it.c` 里那一行挪到对应分支即可。

## 9. 限值与安全

- 电流：脚本默认 `current_lim = 30 A`（EA60 6S 建议 25~35 A 起，按温升和推力实测再放）。
- 看门狗：ODrive 侧 `enable_watchdog = True`、`watchdog_timeout = 0.2 s`；
  主控掉线/停机时把对应轴 `requested_state` 置 IDLE（`ODRIVE_STATE_IDLE = 1`）。
- 母线电压：`0x017` 可读，脚本把 6S 保护设成 9~32 V。
- 急停顺序：`0x018` 清错 → `0x007 = 1`（IDLE）→ 输入置 0。

## 10. 常见问题

| 现象 | 可能原因 |
| --- | --- |
| 收不到心跳 | node id 配错/重号、CAN 波特率不是 1M、缺 120 Ω |
| 位置指令没反应 | 没请求 CLOSED_LOOP（0x007=8）；或标定没过 |
| 电机堵转/电流大 | 极对数写错；编码器方向/零点错；current_lim 过大 |
| 报过压/过流 | 回馈时母线抬高（没刹车电阻）、current_lim 太大 |
| watchdog 报警 | 主控命令频率太低（每轴至少几 Hz，本方案 100 Hz 以上） |

## 11. 还需要确认的参数

- 轮向是否直驱 1:1（决定 AS5047P 装轮上能不能直接用）、减速比、轮半径；
- EA60 具体极对数（当前按 14 对极）；
- 编码器型号与安装位置（决定 `--encoder hall/inc/abs` 和接线）；
- 4 个模块是否都用 ODrive（若是，8 轴全部挂 1 Mbps 总线即可）。
