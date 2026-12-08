#!/usr/bin/env python3
"""从 MDK-ARM/R1.uvprojx 生成 sources.mk（源文件/头文件路径随 Keil 工程走）
替换：Keil 的 armasm 启动文件 -> CMSIS 的 GCC 启动文件；RVDS port -> GCC port。
"""
import xml.etree.ElementTree as ET, os
root = os.path.abspath(os.path.join(os.path.dirname(__file__), '../..'))
mdk = os.path.join(root, 'MDK-ARM')
t = ET.parse(os.path.join(mdk, 'R1.uvprojx')).getroot().find('Targets/Target')

srcs, startup = [], None
for g in t.findall('Groups/Group'):
    for f in g.findall('Files/File'):
        fp = f.findtext('FilePath')
        if not fp:
            continue
        p = os.path.normpath(os.path.join(mdk, fp.replace('\\', '/')))
        if p.lower().endswith('.h'):
            continue
        if p.endswith('startup_stm32h723xx.s'):
            startup = os.path.join(root, 'Drivers/CMSIS/Device/ST/STM32H7xx/Source/Templates/gcc/startup_stm32h723xx.s')
            continue
        if p.endswith('portable/RVDS/ARM_CM4F/port.c'):
            p = os.path.join(root, 'build/gcc/port/port.c')
        srcs.append(p)

incs = [os.path.join(mdk, x) for x in [
    '../Core/Inc', '../Drivers/STM32H7xx_HAL_Driver/Inc', '../Drivers/STM32H7xx_HAL_Driver/Inc/Legacy',
    '../Middlewares/Third_Party/FreeRTOS/Source/include',
    '../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2',
    '../Drivers/CMSIS/Device/ST/STM32H7xx/Include', '../Drivers/CMSIS/Include',
    '../bsp/chassis', '../bsp/uper', '../app_lib', '../app']]
incs += [os.path.join(root, 'build/gcc/inc-shim'), os.path.join(root, 'build/gcc/port')]

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'sources.mk')
with open(out, 'w') as f:
    f.write('# 由 build/gcc/gen_sources.py 从 MDK-ARM/R1.uvprojx 生成，勿手改\n')
    f.write('SRCS_C := \\\n')
    for p in srcs:
        f.write('\t%s \\\n' % p)
    f.write('\nSRCS_S := %s\n\nINCS := \\\n' % startup)
    for i, p in enumerate(incs):
        f.write('\t-I%s%s\n' % (p, ' \\' if i < len(incs) - 1 else ''))
print('sources: %d c, startup: %s' % (len(srcs), os.path.basename(startup)))
