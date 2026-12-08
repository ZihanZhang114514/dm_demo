#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
枭鹰 EA60 (6215 / 170KV / 6S) + MKS ODrive MINI 板级参数配置

默认按"当前方案"配：一块 ODrive MINI 的两个轴各带一个轮向电机（速度环），
舵向仍走原来的 C620/舵机。如果以后舵向也换成 ODrive，加 --axis0-role steer。

用法（一次配一块板，USB 直连）：

    pip install odrive

    # 两个轴都是轮向（最常用）：node0=1, node1=2
    python ea60_swerve_config.py --node0 1 --node1 2 --ratio 1 --encoder abs --cs-gpio 1

    # 参数 + 标定（台架，输出轴要能空转约 0.6 圈）
    python ea60_swerve_config.py --node0 1 --node1 2 --encoder abs --cs-gpio 1 --calibrate

    # 舵向也用 ODrive 时（axis0 位置环）
    python ea60_swerve_config.py --axis0-role steer --node0 1 --node1 2 --encoder abs --cs-gpio 1

重要（编码器位置）：
  AS5047P 必须装在【电机轴】上。ODrive v0.5.x 的 SPI 绝对值编码器 cpr 必须等于
  芯片分辨率（AS5047P = 16384），装在减速后的轮轴上会让换相角算错。
  轮和电机 1:1 直驱时，"轮上"就等于"电机轴"，可以直接用。
  有减速比时请先看 tools/odrive/README.md 的 2.1 节。
"""

import argparse
import os
import sys
import time

# 允许直接指向 MKS-ODrive 仓库里的 tools 目录（不用 pip 安装也能跑）
_tools = os.environ.get("ODRIVE_TOOLS")
if _tools and os.path.isdir(_tools) and _tools not in sys.path:
    sys.path.insert(0, _tools)

try:
    import odrive
    from odrive.enums import (
        AXIS_STATE_FULL_CALIBRATION_SEQUENCE,
        AXIS_STATE_IDLE,
        CONTROL_MODE_POSITION_CONTROL,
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


# ----------------------------- 默认参数 -----------------------------
POLE_PAIRS = 14            # EA60 6215 常见 24N28P = 14 对极，务必和厂家参数核对
KV = 170.0
CURRENT_LIM = 30.0         # [A] 单轴电流上限，EA60 6S 建议从 25~35A 起
CALIB_CURRENT = 10.0       # [A] 标定电流
CAN_BAUD = 1000000         # 和 STM32 FDCAN2 的 1Mbps 一致
STEER_VEL_LIMIT = 6.0      # [turn/s] 舵向轴转速上限
WHEEL_VEL_LIMIT = 20.0     # [turn/s] 轮向轴转速上限（14 对极 6S 空载约 63 turn/s）
WATCHDOG_TIMEOUT = 0.2     # [s] 主控 CAN 心跳丢失后 ODrive 自动停机
BRAKE_RESISTANCE = 0.0     # [ohm] 没装刹车电阻就 0（禁用）
UNDERVOLTAGE_TRIP = 9.0    # [V] 6S 最低保护
OVERVOLTAGE_TRIP = 32.0    # [V] 6S 回馈/过压保护


def build_encoder_cfg(ax, encoder, pole_pairs, lines, cs_gpio):
    cfg = ax.encoder.config
    cfg.bandwidth = 1000.0

    if encoder == "hall":
        # 电机轴霍尔：每电角度 6 个状态
        cfg.mode = ENCODER_MODE_HALL
        cfg.cpr = 6 * pole_pairs
        cfg.ignore_illegal_hall_state = True
    elif encoder == "inc":
        cfg.mode = ENCODER_MODE_INCREMENTAL
        cfg.cpr = 4 * lines
    elif encoder == "abs":
        # SPI 绝对值（AS5047P 等），cpr 必须是芯片分辨率
        cfg.mode = ENCODER_MODE_SPI_ABS_AMS
        cfg.cpr = 16384
        cfg.abs_spi_cs_gpio_pin = cs_gpio
    else:
        raise ValueError("未知编码器类型: %r" % (encoder,))

    print("  encoder: mode=%s cpr=%d" % (encoder, cfg.cpr))


def configure_motor(ax, pole_pairs):
    m = ax.motor.config
    m.pole_pairs = pole_pairs
    m.motor_type = MOTOR_TYPE_HIGH_CURRENT
    m.current_lim = CURRENT_LIM
    m.current_lim_margin = 8.0
    m.calibration_current = min(CALIB_CURRENT, CURRENT_LIM)
    m.resistance_calib_max_voltage = 4.0
    m.torque_constant = 8.27 / KV
    print("  motor  : pole_pairs=%d current_lim=%.1fA kt=%.4f Nm/A"
          % (pole_pairs, CURRENT_LIM, m.torque_constant))


def configure_axis(ax, node_id, role):
    """role: 'wheel' 速度环 / 'steer' 位置环"""
    ax.config.can_node_id = node_id
    ax.config.can_heartbeat_rate_ms = 100
    ax.config.enable_watchdog = True
    ax.config.watchdog_timeout = WATCHDOG_TIMEOUT
    ax.config.startup_closed_loop_control = False

    c = ax.controller.config
    c.input_mode = INPUT_MODE_PASSTHROUGH
    c.enable_vel_limit = True

    if role == "steer":
        c.control_mode = CONTROL_MODE_POSITION_CONTROL
        c.vel_limit = STEER_VEL_LIMIT
    else:
        c.control_mode = CONTROL_MODE_VELOCITY_CONTROL
        c.vel_limit = WHEEL_VEL_LIMIT

    print("  %-5s  : node_id=%d control_mode=%d vel_limit=%.1f turn/s"
          % (role, node_id, c.control_mode, c.vel_limit))


def calibrate(ax, name, timeout_s=25.0):
    print("  [%s] 开始标定，电机将转动约 0.6 圈 ..." % name)
    ax.requested_state = AXIS_STATE_FULL_CALIBRATION_SEQUENCE

    t0 = time.time()
    while ax.current_state != AXIS_STATE_IDLE:
        if time.time() - t0 > timeout_s:
            print("  [%s] 标定超时" % name)
            return False
        time.sleep(0.1)

    time.sleep(0.3)

    ok = True
    if ax.motor.error:
        print("  [%s] motor.error = 0x%X" % (name, ax.motor.error))
        ok = False
    if ax.encoder.error:
        print("  [%s] encoder.error = 0x%X" % (name, ax.encoder.error))
        ok = False

    if ok:
        ax.motor.config.pre_calibrated = True
        ax.encoder.config.pre_calibrated = True
        print("  [%s] 标定完成，结果写入 NVM" % name)

    return ok


def main():
    p = argparse.ArgumentParser(description="EA60 + ODrive MINI 板级参数配置")
    p.add_argument("--serial", default=None, help="ODrive 序列号（多块板子时用）")
    p.add_argument("--node0", type=int, default=1, help="axis0 的 CAN node id (1-63)")
    p.add_argument("--node1", type=int, default=2, help="axis1 的 CAN node id (1-63)")
    p.add_argument("--axis0-role", choices=("wheel", "steer"), default="wheel",
                   help="axis0 角色：wheel=轮向速度环（默认），steer=舵向位置环")
    p.add_argument("--ratio", type=float, default=1.0,
                   help="电机:轴 的减速比，仅用于打印提示（1=直驱）")
    p.add_argument("--encoder", choices=("hall", "inc", "abs"), default="abs")
    p.add_argument("--enc-lines", type=int, default=1000,
                   help="增量编码器线数（--encoder inc 时使用）")
    p.add_argument("--cs-gpio", type=int, default=1,
                   help="SPI 绝对值编码器 CS 引脚（--encoder abs 时使用）")
    p.add_argument("--pole-pairs", type=int, default=POLE_PAIRS)
    p.add_argument("--calibrate", action="store_true", help="同时做电机/编码器标定")
    args = p.parse_args()

    if not (1 <= args.node0 <= 63 and 1 <= args.node1 <= 63):
        print("node id 必须在 1..63")
        return 1
    if args.node0 == args.node1:
        print("两个轴不能共用 node id")
        return 1

    if args.encoder == "abs" and args.ratio > 1.0:
        print("!! AS5047P 装在减速后的轴上（ratio=%.2f），这个固件不支持：" % args.ratio)
        print("   v0.5.x 的 SPI 绝对值编码器 cpr 必须等于 16384，装在输出轴会让")
        print("   换相角算错、标定报 ERROR_CPR_POLEPAIRS_MISMATCH。")
        print("   先把编码器挪到电机轴，或者按 README 2.1 改固件。")
        return 1

    print("连接 ODrive ...")
    try:
        odrv = odrive.find_any(serial_number=args.serial) if args.serial else odrive.find_any()
    except Exception as exc:
        print("连接失败：%s" % exc)
        return 1
    print("已连接，固件 %s" % odrv.fw_version)

    # 板级参数
    odrv.can.set_baud_rate(CAN_BAUD)
    odrv.config.brake_resistance = BRAKE_RESISTANCE
    odrv.config.dc_bus_undervoltage_trip_level = UNDERVOLTAGE_TRIP
    odrv.config.dc_bus_overvoltage_trip_level = OVERVOLTAGE_TRIP
    print("板级: CAN=%d bps, brake=%s, Vbus 保护 %.1f~%.1fV"
          % (CAN_BAUD, "off" if BRAKE_RESISTANCE <= 0 else "on",
             UNDERVOLTAGE_TRIP, OVERVOLTAGE_TRIP))

    axes = (("axis0", odrv.axis0, args.axis0_role, args.node0),
            ("axis1", odrv.axis1, "wheel", args.node1))
    for name, ax, role, node in axes:
        print("配置 %s" % name)
        configure_motor(ax, args.pole_pairs)
        build_encoder_cfg(ax, args.encoder, args.pole_pairs, args.enc_lines, args.cs_gpio)
        configure_axis(ax, node, role)

    if args.ratio != 1.0:
        print("")
        print("提示：减速比 %.2f:1，轮角度 = 电机角度 / %.2f（换算在主控里做）"
              % (args.ratio, args.ratio))

    if args.calibrate:
        ok = calibrate(odrv.axis0, "axis0") and calibrate(odrv.axis1, "axis1")
        if not ok:
            print("标定失败，参数已写入但先别上车；排查后重跑")
    else:
        print("未做标定（--calibrate）。首次使用建议先标定，否则闭环会报错。")

    odrv.save_configuration()
    print("参数已保存到 NVM，重启生效 ...")
    try:
        odrv.reboot()
    except Exception:
        pass
    print("完成。下一步：接 CAN，主控按 1Mbps 经典帧发命令（见 README）。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
