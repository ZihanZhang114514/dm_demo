#include "chassis.h"
#include "uper_control.h"
#include "chassis_control.h"

// 静态函数
static void Chassis_Contrary_Calculte(Chassis_Data *chassis_data);
static void Chassis_Pid_Init(void);
static float Angle_To_Rad(float angle);
static float Speed_Transform(float speed);
// static float Angle_Normalize(float angle); // 原舵轮代码使用，已停用
// static float Rad_To_Angle(float rad);       // 原舵轮代码使用，已停用

DJI_C620_HandleTypeDef wheelLF;
DJI_C620_HandleTypeDef wheelLB;
DJI_C620_HandleTypeDef wheelRF;
DJI_C620_HandleTypeDef wheelRB;
// pid结构体
PID_T pid_w = {0};


float a = 0.001f;

/* 锁头静摩擦补偿：误差越过死区后，Vw 至少给到"麦轮真能转起来"的量。
 * P 输出掉在起步门槛以下时，车轮动不动取决于摩擦/打滑，表现为原地小幅左右摆；
 * 这里保证"要动就动得起来"。
 * 现场如果变成"一顿一顿"（每次修正量太猛），把它调小；0 = 关闭。 */
#define YAW_MIN_PULSE   0.05f

/* ===== yaw 环抗卷绕：陀螺门控积分 =====
 * 死结：静止打滑时 P 输出低于摩擦门槛，车不动，积分就一路堆，越过门槛后把车推过头
 *       → 误差反号 → 又被存量推回来 → "停稳后左右摆"的极限环。
 * 做法：只在"车基本没动"（|ω| < 门限）时允许积分累加——这一段纯粹用来顶静摩擦；
 *       车一旦真转起来就冻结积分，过零（误差反号）再清零。
 *       这样积分只负责"把车顶动"，不参与"把车推过头"。 */
#define YAW_INT_GATE_RATE   0.035f   // rad/s（≈2°/s）：|ω| 超过它视为"车在动" → 冻结积分
#define YAW_INT_LIMIT       0.25f    // 积分项上限（Vw）：够顶静摩擦，过大又会造成过冲

static float s_err_yaw_prev = 0.0f;  // 上一次 yaw 误差（rad），用于判断过零
static float s_yaw_dir_used = 1.0f;  // 上一次用的锁头方向（方向翻转时清积分）

/* ===== yaw 环速率阻尼（用陀螺角速度当 D 项）=====
 * 为什么不用误差差分做 D：航向是 100Hz 更新、本环 500Hz，误差差分每 10ms 会打一个尖峰，
 * 而且到位后"余速 → 冲过头 → 再拉回"会形成快速左右摆。改用陀螺角速度（干净、低噪声）：
 *     Vw = P·err + I − YAW_RATE_KD · ω            （ω 单位 rad/s）
 * 等价微分时间 ≈ YAW_RATE_KD / kp。
 *
 * 符号依据：485 驱动（gyro_HI14485.c）里 yaw 与 gyro 都取自模块同一坐标系、都不取负
 * （HI14485_YAW_SIGN=+1），所以 ω 与 current_yaw 同向；车身朝目标转时 ω 与 err 同号，
 * 用减号才是阻尼。
 * 若烧录后发现"摆得更凶/越锁越飞"→ 说明 ω 符号与预期相反，把 YAW_RATE_KD 改成负值即可（一处）。 */
#define YAW_RATE_KD        0.5f   // 阻尼系数（Vw 每 rad/s）；0 = 关闭
#define YAW_RATE_DAMP_MAX  1.5f   // 阻尼项单独限幅，防止高速自旋时把输出带飞

/**
 *  @brief 底盘初始化
 *  @param 轮半径
 *  @retval 无
 */
void Chassis_Init(Chassis_Data *chassis, float wheel_radius, float chassis_radius)
{
    chassis->wheel_radius = wheel_radius;     // 轮半径  单位：m
    chassis->chassis_radius = chassis_radius; // 底盘半径  单位：m

    /**  下面这两句是迫不得已  **/
    chassis->target_yaw = 180.0f; //
    chassis->current_yaw = 180.0f;
    chassis->yaw_dir = 1.0f;      // 锁头方向默认正；app 层手动旋转一次后会自动纠正

    Chassis_Pid_Init();
}

/**
 *  @brief 底盘控制
 *  @param 底盘结构体
 *  @param 速度枚举
 *  @param 全场坐标
 *  @param 目标点结构体
 *  @param 是否使用pid
 *  @param 是否自动
 *  @retval 无
 */
void Chassis_Control(Chassis_Data *chassis_data, Chassis_Mode_e chassis_mode,
                     uint8_t pid_flag)
{
    float speed_k = 0.0f;
    float w_k = 0.0f;

    chassis_data->chassis_mode = chassis_mode;

    switch (chassis_data->chassis_mode)
    {
    case stop:
        speed_k = 0.0f;
        w_k = 0.0f;
        break;
    case fine_adjustment:
        speed_k = 0.1f;
        w_k = 0.785f;
        break;
    case low_speed:
        speed_k = 0.3f;
        chassis_data->increase_speed_temp = 2.0f; // 加速度
        chassis_data->reduce_speed_temp = 2.0f;
        w_k = 1.5708f;
        break;
    case mid_speed:
        speed_k = 2.5f;
        chassis_data->increase_speed_temp = 0.6f; // 加速度（原 0.3：满舵要 1s，现在约 0.5s）
        chassis_data->reduce_speed_temp = 2.3f;
        w_k = 2.355f;
        break;
    default:
        break;
    }

    chassis_data->target_world_velocity.Vx = chassis_data->planning_velocity.Vx * speed_k * 0.01f;
    chassis_data->target_world_velocity.Vy = chassis_data->planning_velocity.Vy * speed_k * 0.01f;


    // 是否开启pid  这里一定要注意一下旋转方向的问题
    if (pid_flag)
    {
        /* 锁头方向（app 层手动旋转时学出来的）：+1 = 正 Vw 让航向增大；-1 = 相反。
         * 误差和阻尼都乘这个方向 → 不管陀螺仪/接线/坐标怎么定义，
         * 环里永远是对的负反馈；而 current_yaw 本身不动，
         * 所以坐标变换（-current_yaw）和遥测的符号都不受影响。 */
        float ydir = (chassis_data->yaw_dir < 0.0f) ? -1.0f : 1.0f;

        /* 方向翻转的那一拍清积分：旧积分是在相反方向上攒的，留着会把车顶一下 */
        if (ydir != s_yaw_dir_used)
        {
            pid_w.iout = 0.0f;
            s_err_yaw_prev = 0.0f;
            s_yaw_dir_used = ydir;
        }

        // 计算yaw角误差(这里面的target_yaw 以及 current_yaw 都是角度制  注意！！！)
        chassis_data->err_yaw = ydir * (chassis_data->target_yaw - chassis_data->current_yaw) * ANGLE_PI; // 将误差转化为弧度制
        // yaw角误差归一化
        chassis_data->err_yaw = Limit_Max_Min(chassis_data->err_yaw);

        /* 陀螺门控积分（抗卷绕，见文件头说明）：
         *   车基本没动 → 允许积分累加（顶静摩擦）
         *   车已经转起来 → 冻结积分（不累加，避免推过头） */
        pid_w.integral_enable = (ABS(chassis_data->gyro_z) < YAW_INT_GATE_RATE) ? 1u : 0u;

        /* 过零（误差反号）= 已经越过目标：清掉积分存量，别借着积分的余量继续推 */
        if ((chassis_data->err_yaw > 0.0f && s_err_yaw_prev < 0.0f) ||
            (chassis_data->err_yaw < 0.0f && s_err_yaw_prev > 0.0f))
        {
            pid_w.iout = 0.0f;
        }
        s_err_yaw_prev = chassis_data->err_yaw;

        chassis_data->target_world_velocity.Vw = pid_calc_by_error(&pid_w, chassis_data->err_yaw);

        /* ① 静摩擦补偿（最小脉冲）——只在"车基本没动"时施加：
         *    这一段只负责"把车顶动起来"（打破静摩擦），车一动就撤掉。
         *    以前是无条件施加、而且放在阻尼之后，结果在"误差小、车身还在动"的区间里
         *    永远被强行推回 ±YAW_MIN_PULSE，等于不给刹车 → 形成快速左右摆。 */
        if (ABS(chassis_data->gyro_z) < YAW_INT_GATE_RATE)
        {
            if (chassis_data->target_world_velocity.Vw > 0.0f)
            {
                if (chassis_data->target_world_velocity.Vw < YAW_MIN_PULSE)
                    chassis_data->target_world_velocity.Vw = YAW_MIN_PULSE;
            }
            else if (chassis_data->target_world_velocity.Vw < 0.0f)
            {
                if (chassis_data->target_world_velocity.Vw > -YAW_MIN_PULSE)
                    chassis_data->target_world_velocity.Vw = -YAW_MIN_PULSE;
            }
        }

        /* ② 速率阻尼（D 项用陀螺角速度，见文件头 YAW_RATE_KD 说明）——放在最后，
         *    保证它对最终指令永远有话语权，能压住"余速 → 冲过头 → 再拉回"的快摆。
         *    方向同样乘 ydir：err 已经按方向取过反，阻尼必须跟着反，否则会变成"助跑"。 */
        {
            float damp = YAW_RATE_KD * chassis_data->gyro_z;
            if (damp > YAW_RATE_DAMP_MAX)
                damp = YAW_RATE_DAMP_MAX;
            else if (damp < -YAW_RATE_DAMP_MAX)
                damp = -YAW_RATE_DAMP_MAX;
            chassis_data->target_world_velocity.Vw -= ydir * damp;
        }
    }
    else
    {
        chassis_data->target_world_velocity.Vw = chassis_data->input_world_velocity.Vw * w_k * 0.01f;
    }

    // 坐标系转换
    // 注意：本工程 hold 的航向（current_yaw / MINS500_data.real_yaw_1）是"顺时针为正"，
    //       而世界系->车体系的旋转矩阵要求"逆时针为正"，故这里传 -current_yaw。
    //       （不取反的话车身每转 θ，摇杆方向会偏 2θ：朝南北看似正常、朝东西正好相反。）
    Coordinate_Transform_World_To_Robot(&chassis_data->target_world_velocity, &chassis_data->target_robot_velocity, -chassis_data->current_yaw);
    // 逆解算轮速
    Chassis_Contrary_Calculte(chassis_data);
}

void Chassis_Control_Auto(Chassis_Data *chassis_data)
{

    // 坐标系转换（同上：航向取反，保证摇杆/路径的世界系方向与车身朝向无关）
    Coordinate_Transform_World_To_Robot(&chassis_data->target_world_velocity, &chassis_data->target_robot_velocity, -chassis_data->current_yaw);
    // 逆解算轮速
    Chassis_Contrary_Calculte(chassis_data);
}

/**
 *  @brief 底盘pid初始化
 *  @param 无
 *  @retval 无
 */
static void Chassis_Pid_Init(void)
{
    // pid参数初始化
    // 当前状态（陀螺门控积分版）：
    //   kp=4.0 / ki=0.004 / kd=0 / 死区 0.2°，积分只在车没动时累加（YAW_INT_GATE_RATE），
    //   上限 YAW_INT_LIMIT=0.25，过零清零 —— 既能消静差，又不会形成左右摆的极限环。
    //
    // 历史（换 HI14 CAN 陀螺仪后的实测结论，改参数前先看）：
    //   - kd=4.0 会自激"快速左右摆动"：航向 100Hz 更新、本环 500Hz，误差差分每 10ms 打尖峰 → kd 保持 0；
    //   - kp=4.0：实测对象增益 ≈10.4 °/s 每单位 Vw，40° 阶跃约 1.5s 收到 ±6°、无过冲；
    //   - ki=0.002：消 ±2° 静差用；但曾与轮子起动摩擦死区形成过小极限环（P 输出低于摩擦门槛→
    //     积分堆积→越过门槛推过头→误差反号）。若再出现"停稳后小幅来回摆"，先关 ki，用
    //     YAW_MIN_PULSE 最小脉冲 + 适当放大死区来解决，不要盲目加大积分。
    pid_param_init(&pid_w,
                   PID_Position,
                   6.0f,          // 最大输出 角速度
                   YAW_INT_LIMIT, // 积分限幅（配合门控：只需要"顶静摩擦"的量）
                   0.2,           // 积分分离（rad≈11.5°）
                   0.003491f,     // 死区（0.2度）
                   10.0f,         // 最大误差
                   4.0f,          // kp   （原 3.0；实测 4.0 收敛干净）
                   0.004f,        // ki   （配合陀螺门控：只在车没动时累加，消静差用）
                   0.0f);         // kd   （原 4.0；会自激，保持 0）
}

/**
 *  @brief 全向轮（麦克纳姆轮）底盘逆解算
 *  @param 底盘结构体
 *  @retval 无
 */
static void Chassis_Contrary_Calculte(Chassis_Data *chassis_data)
{
    // 底盘几何参数：全向在底盘坐标系中的半轮距
    // 沿用原舵轮底盘的底盘半径与THETA角换算轮距  前x左y
    float lx = chassis_data->chassis_radius * sinf(Angle_To_Rad(THETA)); // 纵向半轮距 x
    float ly = chassis_data->chassis_radius * cosf(Angle_To_Rad(THETA)); // 横向半轮距 y
    float Vx = chassis_data->target_robot_velocity.Vx;
    float Vy = chassis_data->target_robot_velocity.Vy;
    float Vw = chassis_data->target_robot_velocity.Vw;

    // 麦轮逆运动学解算  轮序: 0=左前(LF) 1=右前(RF) 2=右后(RB) 3=左后(LB)
    // 轮速 = 前后分量 ± 左右分量 ± 旋转分量*(lx+ly)
    // 注意：若实测平移或旋转方向相反，需相应取反 Vy / Vw
    chassis_data->wheel_cal_Speed[0] =  -Vx - Vy + 2*Vw * (lx + ly); // LF
    chassis_data->wheel_cal_Speed[1] =  -Vx + Vy + 2*Vw * (lx + ly); // RF
    chassis_data->wheel_cal_Speed[2] =   Vx + Vy + 2*Vw * (lx + ly); // RB
    chassis_data->wheel_cal_Speed[3] =   Vx - Vy + 2*Vw * (lx + ly); // LB

    // 刹车/雷达错误时急停
    if (chassis_data->stop_flag == 1 || chassis_data->ladar_err_flag == 1)
    {
        chassis_data->wheel_cal_Speed[0] = 0.0f;
        chassis_data->wheel_cal_Speed[1] = 0.0f;
        chassis_data->wheel_cal_Speed[2] = 0.0f;
        chassis_data->wheel_cal_Speed[3] = 0.0f;
    }

    // 底盘无舵向电机，舵向角固定为0
    for (int i = 0; i < 4; i++)
    {
        chassis_data->steer_cal_angle[i] = 0.0f;
        chassis_data->steer_angle[i] = 0.0f;
    }

    // 给电机赋值
    for (int i = 0; i < 4; i++)
    {
        chassis_data->wheel_speed[i] = Speed_Transform(chassis_data->wheel_cal_Speed[i] / chassis_data->wheel_radius); // m/s -> rad/s -> rpm
    }
}

void Velocity_Planning(Chassis_Data *chassis_data)
{
    float increase_speed_temp = chassis_data->increase_speed_temp;
    float reduce_speed_temp = chassis_data->reduce_speed_temp;

    // x向
    float cur_vx = chassis_data->input_world_velocity.Vx;
    float last_vx = chassis_data->planning_velocity.Vx;
    // y向
    float cur_vy = chassis_data->input_world_velocity.Vy;
    float last_vy = chassis_data->planning_velocity.Vy;

    // x向
    if (cur_vx * last_vx >= 0 && (fabsf(cur_vx) - fabsf(last_vx)) >= 0) // 加速
    {
        if (cur_vx >= 0) // 正向加速
        {
            chassis_data->planning_velocity.Vx += increase_speed_temp;
            if (chassis_data->planning_velocity.Vx > cur_vx)
                chassis_data->planning_velocity.Vx = cur_vx;
        }
        else // 反向加速
        {
            chassis_data->planning_velocity.Vx -= increase_speed_temp;
            if (chassis_data->planning_velocity.Vx < cur_vx)
                chassis_data->planning_velocity.Vx = cur_vx;
        }
    }
    else if ((cur_vx * last_vx >= 0 && (fabsf(cur_vx) - fabsf(last_vx)) < 0) || cur_vx * last_vx < 0) // 减速
    {
        if (cur_vx * last_vx >= 0)
        {
            if (last_vx >= 0) // 正向减速 100 → 0
            {
                chassis_data->planning_velocity.Vx -= reduce_speed_temp;
                if (chassis_data->planning_velocity.Vx < cur_vx)
                    chassis_data->planning_velocity.Vx = cur_vx;
            }
            else if (last_vx <= 0) // 反向减速 -100 → 0
            {
                chassis_data->planning_velocity.Vx += reduce_speed_temp;
                if (chassis_data->planning_velocity.Vx > cur_vx)
                    chassis_data->planning_velocity.Vx = cur_vx;
            }
        }
        else
        {
            if (last_vx >= 0) // 正向速度到负向速度的突变  100~-100
            {
                chassis_data->planning_velocity.Vx -= reduce_speed_temp;
                if (chassis_data->planning_velocity.Vx < cur_vx)
                    chassis_data->planning_velocity.Vx = cur_vx;
            }
            else if (last_vx < 0) // 负向速度到正向速度的突变  100~-100
            {
                chassis_data->planning_velocity.Vx += reduce_speed_temp;
                if (chassis_data->planning_velocity.Vx > cur_vx)
                    chassis_data->planning_velocity.Vx = cur_vx;
            }
        }
    }

    // y向
    if (cur_vy * last_vy >= 0 && (fabsf(cur_vy) - fabsf(last_vy)) >= 0) // 加速
    {
        if (cur_vy >= 0) // 正向加速
        {
            chassis_data->planning_velocity.Vy += increase_speed_temp;
            if (chassis_data->planning_velocity.Vy > cur_vy)
                chassis_data->planning_velocity.Vy = cur_vy;
        }
        else // 反向加速
        {
            chassis_data->planning_velocity.Vy -= increase_speed_temp;
            if (chassis_data->planning_velocity.Vy < cur_vy)
                chassis_data->planning_velocity.Vy = cur_vy;
        }
    }
    else if ((cur_vy * last_vy >= 0 && (fabsf(cur_vy) - fabsf(last_vy)) < 0) || cur_vy * last_vy < 0)
    {
        if (cur_vy * last_vy >= 0)
        {
            if (last_vy >= 0) // 正向减速 100 → 0
            {
                chassis_data->planning_velocity.Vy -= reduce_speed_temp;
                if (chassis_data->planning_velocity.Vy < cur_vy)
                    chassis_data->planning_velocity.Vy = cur_vy;
            }
            else if (last_vy <= 0) // 反向减速 -100 → 0
            {
                chassis_data->planning_velocity.Vy += reduce_speed_temp;
                if (chassis_data->planning_velocity.Vy > cur_vy)
                    chassis_data->planning_velocity.Vy = cur_vy;
            }
        }
        else
        {
            if (last_vy >= 0) // 100~-100
            {
                chassis_data->planning_velocity.Vy -= reduce_speed_temp;
                if (chassis_data->planning_velocity.Vy < cur_vy)
                    chassis_data->planning_velocity.Vy = cur_vy;
            }
            else if (last_vy < 0) // 100~-100
            {
                chassis_data->planning_velocity.Vy += reduce_speed_temp;
                if (chassis_data->planning_velocity.Vy > cur_vy)
                    chassis_data->planning_velocity.Vy = cur_vy;
            }
        }
    }
}

/**
 *  @brief 坐标系转化（顺时针旋转矩阵）
 *  @param 世界坐标系
 *  @param 机器人坐标系
 *  @param 底盘yaw角
 *  @retval 无
 */
void Coordinate_Transform_World_To_Robot(Velocity_Data *world_data, Velocity_Data *robot_data, float yaw)
{
    yaw = yaw * ANGLE_PI; // 度数与弧度的转化
    float cos_yaw = cosf(yaw);
    float sin_yaw = sinf(yaw);

    robot_data->Vx = cos_yaw * world_data->Vx + sin_yaw * world_data->Vy;
    robot_data->Vy = -sin_yaw * world_data->Vx + cos_yaw * world_data->Vy;
    robot_data->Vw = world_data->Vw;
}

// 速度转化 由rad/s转化到rpm  rpm = 60 * W / 2 * PI
static float Speed_Transform(float speed)
{
    return speed * (60.0f / (2 * M_PI));
}

// 限幅函数
// 角度归一化到 [-π, π]。
// 注意：原来写的是 3.16159 / -3.17650（约 +181.15° / -182.0°），不是真正的 ±π：
//   误差落在 (180°, 181.15°] 或 [-182.0°, -180°) 时不会被折返，会出现"差 1° 却按 181° 输出"的跳变；
//   锁头正好停在 ±180° 附近时（目标在身后 180°）就会在最大转速上来回翻 —— 这里改成真 ±π。
float Limit_Max_Min(float value)
{
    const float pi = 3.14159265f;

    while (value >  pi)
        value -= 2.0f * pi;
    while (value < -pi)
        value += 2.0f * pi;

    return value;
}

/**
 *  @brief 角度转换
 *  @param 角度 （单位：度）
 *  @retval 弧度制的角度
 */
static float Angle_To_Rad(float angle)
{
    return (angle * 0.0174532925f);
}
// =====================================================================
//  原舵轮底盘逆解算（已停用，独立保留备用）
// =====================================================================
#if 0
/**
 *  @brief 舵轮底盘逆解算（原版）
 *  @param 底盘结构体
 *  @retval 无
 */
static void Chassis_Steer_Contrary_Calculte(Chassis_Data *chassis_data)
{
    // 舵向电机反馈角度  这里将反馈回来的角度转化为弧度   ********重要！*******
    chassis_data->steer_back_angle[0] = Angle_To_Rad(LF_steer.position + DELTA);
    chassis_data->steer_back_angle[1] = Angle_To_Rad(RF_steer.position + DELTA);
    chassis_data->steer_back_angle[2] = Angle_To_Rad(RB_steer.position + DELTA);
    chassis_data->steer_back_angle[3] = Angle_To_Rad(LB_steer.position + DELTA);


    // 底盘信息
    float rx = chassis_data->chassis_radius * sinf(Angle_To_Rad(THETA));
    float ry = chassis_data->chassis_radius * cosf(Angle_To_Rad(THETA));
    float Vx = chassis_data->target_robot_velocity.Vx;
    float Vy = chassis_data->target_robot_velocity.Vy;
    float Vw = chassis_data->target_robot_velocity.Vw;

    // 轮电机解算  前x左y
    chassis_data->wheel_cal_Speed[0] = sqrt(pow((Vx - Vw * ry), 2) + pow((Vy + Vw * rx), 2)); // LF
    chassis_data->wheel_cal_Speed[1] = sqrt(pow((Vx + Vw * ry), 2) + pow((Vy + Vw * rx), 2)); // RF
    chassis_data->wheel_cal_Speed[2] = sqrt(pow((Vx + Vw * ry), 2) + pow((Vy - Vw * rx), 2)); // RB
    chassis_data->wheel_cal_Speed[3] = sqrt(pow((Vx - Vw * ry), 2) + pow((Vy - Vw * rx), 2)); // LB

    //  舵向电机解算
    chassis_data->steer_cal_angle[0] = atan2f((Vy + Vw * rx), (Vx - Vw * ry)) + LF_ANGLE_OFFSET; // LF
    chassis_data->steer_cal_angle[1] = atan2f((Vy + Vw * rx), (Vx + Vw * ry)) + RF_ANGLE_OFFSET; // RF
    chassis_data->steer_cal_angle[2] = atan2f((Vy - Vw * rx), (Vx + Vw * ry)) + RB_ANGLE_OFFSET; // RB
    chassis_data->steer_cal_angle[3] = atan2f((Vy - Vw * rx), (Vx - Vw * ry)) + LB_ANGLE_OFFSET; // LB


    // 是否开启泊车  默认开启
    if (chassis_data->park_flag == 0)
    {
        if (fabsf(Vx) < 0.01f && fabsf(Vy) < 0.01f && fabsf(Vw) < 0.01f)
        {
            if (Vw > 0.0f)
            {
                chassis_data->steer_cal_angle[0] = Angle_To_Rad(180.0f - THETA) + LF_ANGLE_OFFSET; // LF
                chassis_data->steer_cal_angle[1] = Angle_To_Rad(THETA) + RF_ANGLE_OFFSET;           // RF
                chassis_data->steer_cal_angle[2] = -Angle_To_Rad(THETA) + RB_ANGLE_OFFSET;          // RB
                chassis_data->steer_cal_angle[3] = -Angle_To_Rad(180.0f - THETA) + LB_ANGLE_OFFSET; // LB
            }
            else
            {
                chassis_data->steer_cal_angle[0] = -Angle_To_Rad(THETA) + LF_ANGLE_OFFSET;          // LF
                chassis_data->steer_cal_angle[1] = -Angle_To_Rad(180.0f - THETA) + RF_ANGLE_OFFSET; // RF
                chassis_data->steer_cal_angle[2] = Angle_To_Rad(180.0f - THETA) + RB_ANGLE_OFFSET;  // RB
                chassis_data->steer_cal_angle[3] = Angle_To_Rad(THETA) + LB_ANGLE_OFFSET;           // LB
            }

        }
    }
    else // 不开启则保持原舵向
    {
        if (Vx == 0.0f && Vy == 0.0f && Vw == 0.0f)
        {
            chassis_data->steer_cal_angle[0] = chassis_data->last_steer_cal_angle[0];
            chassis_data->steer_cal_angle[1] = chassis_data->last_steer_cal_angle[1];
            chassis_data->steer_cal_angle[2] = chassis_data->last_steer_cal_angle[2];
            chassis_data->steer_cal_angle[3] = chassis_data->last_steer_cal_angle[3];
        }
    }

    // 刹车时泊车
    if (chassis_data->stop_flag == 1 || chassis_data->ladar_err_flag == 1)
    {
        chassis_data->steer_cal_angle[0] = Angle_To_Rad(90.0f - THETA) + LF_ANGLE_OFFSET; // LF
        chassis_data->steer_cal_angle[1] = Angle_To_Rad(THETA - 90.0f) + RF_ANGLE_OFFSET; // RF
        chassis_data->steer_cal_angle[2] = Angle_To_Rad(90.0f - THETA) + RB_ANGLE_OFFSET; // RB
        chassis_data->steer_cal_angle[3] = Angle_To_Rad(THETA - 90.0f) + LB_ANGLE_OFFSET; // LB

        chassis_data->wheel_cal_Speed[0] = 0.0f;
        chassis_data->wheel_cal_Speed[1] = 0 .0f;
        chassis_data->wheel_cal_Speed[2] = 0.0f;
        chassis_data->wheel_cal_Speed[3] = 0.0f;
    }

    // 最小舵角处理
    for (int i = 0; i < 4; i++)
    {
        chassis_data->angle_err[i] = chassis_data->steer_cal_angle[i] - chassis_data->steer_back_angle[i]; // 求出两角误差
        chassis_data->angle_err[i] = Angle_Normalize(chassis_data->angle_err[i]);                          // 角度归一化


        if (chassis_data->angle_err[i] > M_PI / 2 && chassis_data->angle_err[i] <= M_PI)
        {
            chassis_data->steer_cal_angle[i] = chassis_data->steer_back_angle[i] + chassis_data->angle_err[i] - M_PI;
            chassis_data->wheel_cal_Speed[i] = -chassis_data->wheel_cal_Speed[i];
        }
        else if (chassis_data->angle_err[i] >= -M_PI && chassis_data->angle_err[i] < -(M_PI / 2))
        {
            chassis_data->steer_cal_angle[i] = chassis_data->steer_back_angle[i] + chassis_data->angle_err[i] + M_PI;
            chassis_data->wheel_cal_Speed[i] = -chassis_data->wheel_cal_Speed[i];
        }else
        {
            chassis_data->steer_cal_angle[i] = chassis_data->steer_back_angle[i] + chassis_data->angle_err[i];
        }
    }

    // 给上一次舵向角度赋值
    for (int i = 0; i < 4; i++)
    {
        chassis_data->last_steer_cal_angle[i] = chassis_data->steer_cal_angle[i];
    }

    // 给电机赋值
    for (int i = 0; i < 4; i++)
    {
        chassis_data->wheel_speed[i] = Speed_Transform(chassis_data->wheel_cal_Speed[i] / chassis_data->wheel_radius); // 将输出的线速度改为角速度 再改为rpm  m/s -> rad/s -> rpm
        chassis_data->steer_angle[i] = Rad_To_Angle(chassis_data->steer_cal_angle[i]);                                 // 将解算出来的弧度转化为角度
    }
}
#endif // 0

// =====================================================================
//  原舵轮代码使用的辅助函数（已停用，保留备用）
// =====================================================================
#if 0
/**
 * @brief 弧度转角度
 * @param rad 弧度值
 * @retval 角度值（单位：度）
 */
static float Rad_To_Angle(float rad)
{
    return (rad * 57.2957795f); // 180 / π ≈ 57.2957795
}

// 角度归一化
static float Angle_Normalize(float angle)
{
    float m = fmod(angle, 2 * M_PI);

    if (m <= -M_PI)
    {
        m += 2 * M_PI;
    }
    else if (m >= M_PI)
    {
        m -= 2 * M_PI;
    }


    return m;
}



#endif // 0
