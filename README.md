# Parallel Quadruped Wheel-Leg Robot

A four-legged wheel-leg robot project combining a parallel leg mechanism with embedded gait and motion-control firmware.

![Robot hardware, top view](assets/robot-top-view.jpg)

## Project highlights

- STM32F407IGTx firmware project for Keil MDK-ARM.
- Gait generation modules for trot, pace, bound, and standing modes.
- Inverse-kinematics and robot gait-control modules.
- CAN and serial communication code for motor control and debugging.
- Mechanical part files in SolidWorks and 3MF formats, plus linkage and control-architecture diagrams.

## Repository layout

```text
firmware/USTBdog_test/   STM32 firmware and Keil project
mechanical/parts/        Editable part models and 3D-printable parts
assets/                  Robot photo and project diagrams
```

## Firmware

Open `firmware/USTBdog_test/MDK-ARM/USTBdog.uvprojx` in Keil MDK-ARM. The project is configured for an STM32F407IGTx target. Check the pin mapping, motor addresses, power stage, and safety controls against your own hardware before running it.

The firmware snapshot was selected from the supplied archive under the label “TROT gait working version.” That label describes the source package; this repository has not independently verified the robot on hardware.

## Design assets

- [Five-bar parallel leg linkage](assets/five-bar-linkage.svg)
- [Quadruped control architecture](assets/control-architecture.svg)
- [Robot hardware photo](assets/robot-top-view.jpg)

## Scope and licensing

This repository contains the firmware snapshot, selected mechanical part files, and project visuals. Thesis drafts, student-identifying information, school review forms, restricted school materials, and literature copies were left out.

Third-party STM32/CMSIS notices included with the firmware are retained. No reuse license was supplied for the original project code or CAD files, so no license is granted for those materials by this repository. Confirm ownership and add an appropriate license before inviting reuse or contributions.

---

# 四足并联轮腿机器人

本项目围绕四足轮腿机器人，整理了 STM32 控制固件、并联腿机构零件和设计图示。

## 项目内容

- 面向 STM32F407IGTx 的 Keil MDK-ARM 工程。
- 包含小跑、踱步、跳跃步态及站立模式的步态生成模块。
- 包含逆运动学、机器人步态控制、CAN 电机通信和串口调试相关代码。
- 包含 SolidWorks 零件文件、3MF 打印模型及机构/控制示意图。

## 固件说明

使用 Keil MDK-ARM 打开 `firmware/USTBdog_test/MDK-ARM/USTBdog.uvprojx`。上电运行前，请按实际硬件核对引脚映射、电机地址、电源驱动和急停保护。

固件取自原压缩包中标注为“TROT 步态能走版”的快照。仓库保留了该来源说明，但未在此独立进行实机验证。

## 许可

固件中随附的 STM32/CMSIS 第三方许可和声明文件予以保留。原项目代码和 CAD 文件没有附带再分发许可，因此本仓库没有为这些内容授予新的使用许可。若要允许他人复用或贡献代码，请先确认权利并补充合适的许可文件。
