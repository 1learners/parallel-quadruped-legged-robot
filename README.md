# Parallel-Leg Quadruped Robot

A four-legged robot with five-bar parallel legs, driven by eight Xiaomi CyberGear motors and controlled by STM32F407 firmware. Bachelor thesis project at the University of Science and Technology Beijing (January to June 2026).

![Robot hardware, top view](assets/robot-top-view.jpg)

https://github.com/user-attachments/assets/75ee987e-58e7-4628-b93b-f971d869dcfb

## Project highlights

- STM32F407IGTx firmware for Keil MDK-ARM, with a 5 ms control loop.
- Cycloid foot trajectories for the trot, pace and standing modes. The trot gait was tested on the physical robot; the pace gait is implemented but has not been tested on hardware.
- Inverse kinematics for the five-bar parallel leg (foot position to the two hip motor angles).
- CAN communication (1 Mbit/s) with eight CyberGear motors, using a position target with stiffness and damping per leg phase.
- Serial debug output of the foot positions to VOFA+.
- Custom power distribution board that supplies the eight motors from the battery and carries their CAN connectors.
- Mechanical part files in SolidWorks and 3MF formats, plus linkage and control-architecture diagrams.

## Repository layout

```text
firmware/USTBdog_test/         STM32 firmware and Keil project
mechanical/parts/              Editable part models and 3D-printable parts
assets/                        Robot photo, demo video and diagrams
```

## Firmware

Open `firmware/USTBdog_test/MDK-ARM/USTBdog.uvprojx` in Keil MDK-ARM. The project targets an STM32F407IGTx. The firmware's own code is in `Core/`; `Drivers/` contains the STM32 HAL and CMSIS files from ST and Arm.

At power-on, the firmware sets each motor's current position as its zero position. Place the robot in its standing reference pose before switching it on. Check the pin mapping, motor IDs, power supply and emergency stop against your own hardware before running the code.

## Design assets

- [Five-bar parallel leg linkage](assets/five-bar-linkage.svg)
- [Control architecture](assets/control-architecture.svg)
- [Robot hardware photo](assets/robot-top-view.jpg)

## Copyright

Copyright © 2026 Yikai Liu. The project's own code and CAD files are published for viewing only; no license for reuse is granted. The STM32 HAL and CMSIS files in `Drivers/` keep their original licenses.

---

# 四足并联腿机器人

一台采用五连杆并联腿结构的四足机器人，由 8 个小米 CyberGear 电机驱动，用 STM32F407 固件控制。这是北京科技大学的本科毕业设计项目（2026 年 1 月至 6 月）。

## 项目内容

- 面向 STM32F407IGTx 的 Keil MDK-ARM 工程，控制周期 5 ms。
- 小跑、踱步和站立三种模式的摆线足端轨迹。小跑步态已在实机上测试；踱步步态已实现，但尚未在实机上测试。
- 五连杆并联腿的逆运动学（足端位置到两个髋部电机角度）。
- 通过 CAN（1 Mbit/s）控制 8 个 CyberGear 电机，按摆动相和支撑相设置刚度与阻尼。
- 通过串口把足端位置发送到 VOFA+ 调试。
- 自制分电板：把电池电源分配给 8 个电机，并集成电机的 CAN 接口。
- SolidWorks 零件文件、3MF 打印模型，以及机构和控制架构示意图。

## 仓库结构

```text
firmware/USTBdog_test/         STM32 固件和 Keil 工程
mechanical/parts/              可编辑的零件模型和 3D 打印文件
assets/                        机器人照片、演示视频和示意图
```

## 固件说明

使用 Keil MDK-ARM 打开 `firmware/USTBdog_test/MDK-ARM/USTBdog.uvprojx`，目标芯片为 STM32F407IGTx。项目代码在 `Core/` 中，`Drivers/` 中是 ST 和 Arm 提供的 HAL 与 CMSIS 文件。

固件上电时会把每个电机的当前位置设为零点，所以开机前要把机器人摆成站立参考姿态。运行前请按实际硬件核对引脚、电机 ID、电源和急停。

## 设计图示

- [五连杆并联腿机构](assets/five-bar-linkage.svg)
- [控制架构](assets/control-architecture.svg)
- [机器人实物照片](assets/robot-top-view.jpg)

## 版权

Copyright © 2026 Yikai Liu。项目自有的代码和 CAD 文件仅供查看，未授予复用许可。`Drivers/` 中的 STM32 HAL 和 CMSIS 文件保留其原有许可。
