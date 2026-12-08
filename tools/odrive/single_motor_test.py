#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
枭鹰 EA60 单电机台架测试（USB / odrivetool 直连，一块 ODrive MINI 的一块轴）

分三步，可以只跑其中一步：
  1) 电机参数 + 电机标定（不需要编码器）
  2) 无感（sensorless）转动测试：验证极对数、相序、供电和电流
  3) 编码器 + 闭环测试：验证 AS5047P / 霍尔 / 增量编码器

常用命令：

    # 电机标定 + 无感转 3 秒（第一次一定先跑这个，轮子/桨都别装）
    python single_motor_test.py --axis 0 --pole-pairs 14 --current-lim 20

    # 只做电机标定
    python single_motor_test.py --axis 0 --stage motor

    # 装好 AS5047P（必须在电机轴上！）后做编码器标定 + 闭环速度测试
    python single_motor_test.py --axis 0 --stage encoder --encoder abs --cs-gpio 1

    # 编码器在减速后的轮轴上（减速比 R）：本固件不支持，脚本会直接报错退出
    python single_motor_test.py --axis 0 --stage encoder --encoder abs --ratio 10

安全说明：
  - 台架测试时电机空载，轮子、螺旋桨全部拆掉；
  - 电流上限从 20 A 起，看温升和声音再往上放；
  - 任何一步报错，脚本会把轴切回 IDLE 再退出。
"""

import argparse
import math
import os
import sys
import time

# 允许直接指向 MKS-ODrive 仓库里的 tools 目录（不用 pip 安装也能跑）：
#   set ODRIVE_TOOLS=C:\...\ODriveMINI-fw-v0.5.1-20250326\...\tools
_tools = os.environ.get("ODRIVE_TOOLS")
if _tools and os.path.isdir(_tools) and _tools not in sys.path:
    sys.path.insert(0, _tools)

try:
    import odrive
    from odrive.enums import (
        AXIS_STATE_CLOSED_LOOP_CONTROL,
        AXIS_STATE_FULL_CALIBRATION_SEQUENCE,
        AXIS_STATE_IDLE,
        AXIS_STATE_MOTOR_CALIBRATION,
        AXIS_STATE_SENSORLESS_CONTROL,
        CONTROL_MODE_VELOCITY_CONTROL,
        ENCODER_MODE_HALL,
        ENCODER_MODE_INCREMENTAL,
        ENCODER_MODE_SPI_ABS_AMS,
        INPUT_MODE_PASSTHROUGH,
        MOTOR_TYPE_HIGH_CURRENT,
    )
except ImportError:
    print("找不到 odrive 库，二选一：")
    print("  1) 用 ODrive 仓库自带的工具（推荐，版本和固件匹配）：")
    print('     set ODRIVE_TOOLS=C:\\...\\MKS-ODrive\\...\\tools')
    print("     并装依赖：python -m pip install pyusb pyserial intelhex matplotlib monotonic appdirs")
    print("  2) 或 pip install odrive（注意版本不一定是 0.5.1）")
    print("另外 Windows 需要先用 Zadig 给 ODrive 装 libusb 驱动。")
    sys.exit(1)


# ------------------------------ 小工具 ------------------------------

def get_axis(odrv, index):
    return odrv.axis0 if index == 0 else odrv.axis1


def describe_error(code):
    if code == 0:
        return "0"
    hints = {
        0x00000001: "INVALID_STATE（当前状态不允许/标定没做）",
        0x00000002: "DC_BUS_UNDER_VOLTAGE（母线欠压）",
        0x00000004: "DC_BUS_OVER_VOLTAGE（母线过压）",
        0x00000008: "CURRENT_LIMIT_VIOLATION（电流超限）",
        0x00000010: "BRAKE_RESISTOR_DISARMED",
        0x00000020: "MOTOR_DISARMED",
        0x00000040: "MOTOR_FAILED（电机报错，看 motor.error）",
        0x00000080: "SENSORLESS_ESTIMATOR_FAILED",
        0x00000100: "ENCODER_FAILED（编码器报错，看 encoder.error）",
        0x00000200: "CONTROLLER_FAILED（控制器参数/增益问题）",
        0x00000400: "POS_CTRL_DURING_SENSORLESS",
        0x00000800: "WATCHDOG_TIMER_EXPIRED（主控没喂狗）",
    }
    return "0x%X %s" % (code, hints.get(code & 0xFFFF, "（未列出，查 odrivetools 手册）"))


def wait_until(ax, states, timeout_s, name):
    t0 = time.time()
    while ax.current_state not in states:
        if time.time() - t0 > timeout_s:
            print("  [超时] 等待 %s 失败，当前状态 %d" % (name, ax.current_state))
            return False
        time.sleep(0.05)
    return True


def wait_leave_idle(ax, timeout_s=3.0):
    # 请求状态后先等状态机真正离开 IDLE，避免把还没开始误判成已完成
    t0 = time.time()
    while ax.current_state == AXIS_STATE_IDLE:
        if time.time() - t0 > timeout_s:
            return False
        time.sleep(0.02)
    return True


def safe_stop(ax):
    try:
        ax.controller.input_vel = 0.0
    except Exception:
        pass
    try:
        ax.requested_state = AXIS_STATE_IDLE
    except Exception:
        pass


def report(ax, tag):
    ok = True
    print("  [%s] axis.state=%d axis.error=%s" % (tag, ax.current_state, describe_error(ax.error)))
    if ax.error:
        ok = False
    if ax.motor.error:
        print("  [%s] motor.error=0x%X" % (tag, ax.motor.error))
        ok = False
    if ax.encoder.error:
        print("  [%s] encoder.error=0x%X" % (tag, ax.encoder.error))
        ok = False
    return ok


# ------------------------------ 配置 ------------------------------

def configure_board(odrv):
    odrv.config.brake_resistance = 0.0          # 没装刹车电阻
    odrv.config.dc_bus_undervoltage_trip_level = 9.0
    odrv.config.dc_bus_overvoltage_trip_level = 32.0
    print("板级: Vbus %.1f V, 保护 9~32 V" % odrv.vbus_voltage)


def configure_motor(ax, args):
    m = ax.motor.config
    m.pole_pairs = args.pole_pairs
    m.motor_type = MOTOR_TYPE_HIGH_CURRENT
    m.current_lim = args.current_lim
    m.current_lim_margin = 8.0
    m.calibration_current = min(10.0, args.current_lim)
    m.resistance_calib_max_voltage = 4.0
    m.torque_constant = 8.27 / args.kv
    ax.controller.config.control_mode = CONTROL_MODE_VELOCITY_CONTROL
    ax.controller.config.input_mode = INPUT_MODE_PASSTHROUGH
    ax.controller.config.enable_vel_limit = True
    ax.controller.config.vel_limit = 30.0
    print("电机: pole_pairs=%d, Kt=%.4f Nm/A, current_lim=%.1f A"
          % (args.pole_pairs, m.torque_constant, args.current_lim))


# ------------------------------ 各阶段 ------------------------------

def stage_motor(ax):
    print("== 电机标定（不需要编码器，电机会轻微抖动）==")
    ax.requested_state = AXIS_STATE_MOTOR_CALIBRATION
    if not wait_leave_idle(ax):
        print("  [失败] 状态机没有进入标定，检查 axis.error")
        safe_stop(ax)
        return False
    if not wait_until(ax, {AXIS_STATE_IDLE}, 15.0, "motor calibration"):
        safe_stop(ax)
        return False

    time.sleep(0.2)
    if not report(ax, "motor-calib"):
        safe_stop(ax)
        return False

    print("  R=%.2f mOhm, L=%.1f uH"
          % (ax.motor.config.phase_resistance * 1000.0,
             ax.motor.config.phase_inductance * 1e6))
    return True


def stage_sensorless(ax, args):
    print("== 无感测试（encoder 不参与，用来验证电机和供电）==")
    ramp = ax.config.sensorless_ramp
    ramp.current = min(10.0, args.current_lim)
    ramp.ramp_time = 0.5
    ramp.ramp_distance = math.pi
    ramp.accel = 200.0
    ramp.vel = args.ramp_vel          # 电角度 rad/s：800 -> 约 545 rpm（14 对极）
    ramp.finish_on_vel = True
    ramp.finish_distance = 1e6

    ax.controller.config.control_mode = CONTROL_MODE_VELOCITY_CONTROL
    ax.controller.config.input_mode = INPUT_MODE_PASSTHROUGH
    ax.controller.input_vel = args.vel   # 先给目标：无感启动结束时直接接上，不来回冲

    ax.requested_state = AXIS_STATE_SENSORLESS_CONTROL
    time.sleep(1.0)
    if ax.requested_state != AXIS_STATE_SENSORLESS_CONTROL:
        report(ax, "sensorless-enter")
        safe_stop(ax)
        return False

    target = args.vel
    print("  目标转速 %.2f turn/s（约 %.0f rpm），保持 %.0f s"
          % (target, target * 60.0, args.seconds))
    ok = True
    dt = 0.2
    for i in range(int(args.seconds / dt)):
        ax.controller.input_vel = target
        time.sleep(dt)
        try:
            vel = ax.sensorless_estimator.vel_estimate
        except Exception:
            vel = float("nan")
        iq = ax.motor.current_control.Iq_measured
        print("    t=%.1fs  vel=%.2f turn/s  Iq=%.1f A  Vbus=%.1f V"
              % ((i + 1) * dt, vel, iq, ax.vbus_voltage))
        if ax.error:
            ok = False
            break

    ax.controller.input_vel = 0.0
    time.sleep(0.2)
    safe_stop(ax)
    if not ok:
        report(ax, "sensorless-run")
    return ok


def stage_encoder(ax, args):
    if args.ratio > 1.0:
        print("!! 编码器装在减速后的轴上（ratio=%.2f），这个固件不支持：" % args.ratio)
        print("   ODrive v0.5.x 的 SPI 绝对值编码器直接把 14 bit 原始值当 count 用，")
        print("   cpr 必须等于 16384；装在输出轴会导致换相角算错，标定会报")
        print("   ERROR_CPR_POLEPAIRS_MISMATCH。")
        print("   方案：把编码器挪到电机轴，或者改固件做比例换算。")
        return False

    print("== 编码器配置 + 标定（AS5047P 在电机轴上，ratio=1 直驱）==")
    e = ax.encoder.config
    e.bandwidth = 1000.0
    if args.encoder == "abs":
        e.mode = ENCODER_MODE_SPI_ABS_AMS
        e.cpr = 16384
        e.abs_spi_cs_gpio_pin = args.cs_gpio
    elif args.encoder == "hall":
        e.mode = ENCODER_MODE_HALL
        e.cpr = 6 * args.pole_pairs
        e.ignore_illegal_hall_state = True
    else:
        e.mode = ENCODER_MODE_INCREMENTAL
        e.cpr = 4 * args.enc_lines
    e.pre_calibrated = False
    ax.motor.config.pre_calibrated = True     # 电机已经标定过

    ax.requested_state = AXIS_STATE_FULL_CALIBRATION_SEQUENCE
    if not wait_leave_idle(ax):
        print("  [失败] 状态机没有进入标定，检查 axis.error")
        safe_stop(ax)
        return False
    if not wait_until(ax, {AXIS_STATE_IDLE}, 30.0, "encoder offset calibration"):
        safe_stop(ax)
        return False
    time.sleep(0.3)
    if not report(ax, "encoder-calib"):
        safe_stop(ax)
        return False

    print("  闭环速度测试 ...")
    ax.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
    time.sleep(0.3)
    if ax.current_state != AXIS_STATE_CLOSED_LOOP_CONTROL:
        report(ax, "closed-loop-enter")
        safe_stop(ax)
        return False

    ok = True
    dt = 0.2
    for i in range(int(args.seconds / dt)):
        ax.controller.input_vel = args.vel
        time.sleep(dt)
        print("    t=%.1fs  vel=%.2f turn/s  pos=%.3f turn  Iq=%.1f A"
              % ((i + 1) * dt,
                 ax.encoder.vel_estimate,
                 ax.encoder.pos_estimate,
                 ax.motor.current_control.Iq_measured))
        if ax.error:
            ok = False
            break

    ax.controller.input_vel = 0.0
    time.sleep(0.2)
    safe_stop(ax)
    if not ok:
        report(ax, "closed-loop-run")
    return ok


# ------------------------------ main ------------------------------

def main():
    p = argparse.ArgumentParser(description="EA60 单电机台架测试")
    p.add_argument("--serial", default=None, help="ODrive 序列号（多块板时指定）")
    p.add_argument("--axis", type=int, choices=(0, 1), default=0)
    p.add_argument("--stage", choices=("all", "motor", "sensorless", "encoder"), default="all")
    p.add_argument("--pole-pairs", type=int, default=14)
    p.add_argument("--kv", type=float, default=170.0)
    p.add_argument("--current-lim", type=float, default=20.0)
    p.add_argument("--vel", type=float, default=10.0, help="测试转速 [turn/s]")
    p.add_argument("--ramp-vel", type=float, default=800.0,
                   help="无感启动到闭环的切换转速 [电角度 rad/s]")
    p.add_argument("--seconds", type=float, default=3.0)
    p.add_argument("--encoder", choices=("abs", "hall", "inc"), default="abs")
    p.add_argument("--enc-lines", type=int, default=1000)
    p.add_argument("--cs-gpio", type=int, default=1)
    p.add_argument("--ratio", type=float, default=1.0,
                   help="电机:编码器所在轴 的减速比；直驱（编码器在电机轴）填 1")
    args = p.parse_args()

    print("连接 ODrive ...")
    try:
        odrv = odrive.find_any(serial_number=args.serial) if args.serial else odrive.find_any()
    except Exception as exc:
        print("连接失败：%s" % exc)
        return 1
    print("已连接，固件 %s" % odrv.fw_version)

    configure_board(odrv)
    ax = get_axis(odrv, args.axis)
    print("测试 axis%d" % args.axis)
    configure_motor(ax, args)

    ok = True
    try:
        if args.stage in ("all", "motor"):
            ok = stage_motor(ax) and ok
        if ok and args.stage in ("all", "sensorless"):
            ok = stage_sensorless(ax, args) and ok
        if ok and args.stage == "encoder":
            ok = stage_encoder(ax, args) and ok
            odrv.save_configuration()
            print("编码器标定结果已保存")
    finally:
        safe_stop(ax)

    print("")
    if ok:
        print("完成。下一步：")
        print("  1) 看电机转向是否和整车定义一致，反了改 motor.config.direction 的符号；")
        print("  2) 编码器装电机轴时，手转一圈 pos_estimate 应该正好走 ±1 turn；")
        print("  3) 都没问题再按 README 里的步骤配 CAN（1 Mbps，node id）。")
    else:
        print("有报错，先排查再继续。常见：极对数写错、相序接反、供电不足、编码器装错位置。")
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
