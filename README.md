# Leggy

Leggy 是一台五连杆双足轮腿机器人。本仓库为其 2025 赛季底盘控制固件，运行于 STM32H723，使用 C 语言编写。

## 功能

- **平衡控制**：基于 LQR，反馈增益随腿长变化。
- **腿部控制**：五连杆运动学与 VMC（虚拟模型控制），将腿部推力和摆角力矩映射为关节力矩。
- **速度估计**：卡尔曼滤波融合轮速与加速度，抑制打滑影响。
- **姿态调节**：横滚补偿、双腿防劈叉与腿长调节。
- **离地检测与跳跃**：根据支持力判断离地状态，并控制伸腿与收腿。

## 目录

| 路径 | 内容 |
| --- | --- |
| `USERCODE/robot_core/APP` | 整机行为、底盘与云台等应用层 |
| `USERCODE/robot_core/Algorithm` | LQR、VMC、卡尔曼滤波、PID 等算法 |
| `USERCODE/robot_core/Base` | 底盘解算、通信与外设封装 |
| `USERCODE/robot_core/Devices` | 传感器驱动 |
| `Core`、`Drivers`、`Middlewares` | STM32CubeMX 生成代码与第三方库 |
| `MDK-ARM` | Keil MDK 工程 |

## 构建

使用 Keil MDK 打开 `MDK-ARM/board_dm_h7.uvprojx`。

电机驱动库是独立模块，未包含在本仓库中。编译前需将其放入 `USERCODE/robot_core/Devices/MOTOR`。

## 致谢

卡尔曼滤波、四元数 EKF 等模块使用了 Wang Hongxi 的实现，其余参考资料见源码注释。第三方代码的版权归原作者所有。
