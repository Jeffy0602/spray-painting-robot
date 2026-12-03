# 拉线式喷涂示教系统下位机

`USB_to_peripheral` 是拉线式喷涂示教系统的实时采集与解算固件。系统使用三根拉线位移传感器和一只姿态传感器测量示教枪的位姿，由 FPGA 完成传感器汇聚和总线接口，GD32F470 负责线长换算、三边定位、姿态滤波、坐标回传及 USB 固件数据接收，最终由 FPGA 将结果发送给工业机器人。

项目的核心目标不是单纯采集传感器，而是在较大的工作距离下，把三路线长稳定地转换为喷枪位置，并与 IMU 姿态和机器人坐标系统一起来。

## 系统组成

```mermaid
flowchart LR
    L1[拉线传感器 L1] --> FPGA
    L2[拉线传感器 L2] --> FPGA
    L3[拉线传感器 L3] --> FPGA
    IMU[姿态传感器 IMU] --> FPGA
    FPGA <-->|EXMC 16 位并行总线| MCU[GD32F470]
    MCU <-->|SPI| FLASH[NOR Flash]
    PC[上位机] <-->|USB CDC / XMODEM-CRC| MCU
    MCU -->|坐标、姿态、线长| FPGA
    FPGA --> ROBOT[工业机器人]
```

主要数据流如下：

1. FPGA 从三根拉线传感器和姿态传感器读取原始数据。
2. GD32 通过 EXMC 访问 FPGA 寄存器，获得编码器计数、外部线长及 IMU 数据。
3. GD32 将编码器计数换算成拉出长度，并叠加外部线长。
4. 三路线长通过三边定位算法求出传感器坐标系中的位置。
5. IMU 输出经过圆周平均滤波，位置和线长经过滑动平均滤波。
6. 坐标、姿态和线长按约定比例写回 FPGA，再由 FPGA 转发给机器人。

## 主要功能

- 三拉线传感器数据采集和长度换算
- 三球交会/三边定位
- 位置、线长和姿态的实时滤波
- IMU 欧拉角读取、轴向适配和姿态回传
- FPGA 与 GD32 的 EXMC 并行总线通信
- USB CDC 虚拟串口与 XMODEM-CRC 数据传输
- SPI NOR Flash 擦除、写入和回读校验
- 拉线示教系统的整机参数标定工具

## 硬件与工具链

| 项目 | 当前配置 |
| --- | --- |
| 主控制器 | GD32F470ZI |
| 开发环境 | Keil MDK / µVision 5 |
| 编译器 | ARMCC 5.06 update 7 |
| 器件支持包 | GigaDevice.GD32F4xx_DFP 3.4.0 |
| Keil 目标 | `USBD_VCP` |
| 编译宏 | `GD32F470`, `USE_USB_FS` |
| FPGA 总线 | EXMC NOR/SRAM 模式，16 位数据总线 |
| FPGA 基地址 | `0x64000000` |
| 实时任务 | TIMER2 周期中断，代码目标周期为 5 ms |

## 目录结构

```text
USB_to_ peripheral/
├─ User/                        应用入口
├─ Projects/MDK-ARM/            Keil 工程、主程序与位姿计算核心
├─ Drivers/
│  ├─ BSP/FMC/                  FPGA 并行总线驱动
│  ├─ NORFLASH/                 SPI NOR Flash 驱动
│  └─ SYSTEM/                   系统、延时和串口基础代码
├─ Middlewares/USB/             USB CDC、XMODEM 与固件传输逻辑
├─ 485_TEST10/                  FPGA 侧相关实验工程
├─ calibrate_ppc.m              拉线比例系数标定工具
├─ calibrate_anchors.m          锚点、比例系数与外部线长联合标定工具
├─ calibration_core.c           坐标系与手眼变换辅助实现
├─ math_utils.c                 旋转矩阵、四元数和 SVD 工具
└─ Output/                      Keil 编译产物
```

## 构建和烧录

1. 安装 Keil MDK、ARMCC 5.06 和 GD32F4xx DFP 3.4.0。
2. 打开 `Projects/MDK-ARM/GD32F470.uvprojx`。
3. 选择 `USBD_VCP` 目标并执行 Rebuild。
4. 生成的 `Output/GD32F470.hex` 可通过 J-Link 或项目既有烧录流程写入设备。
5. 上位机通过 USB CDC 识别虚拟串口；当设备进入数据传输模式后，可按 XMODEM-CRC 协议发送数据。

仓库中保留的一次构建记录为 `0 Error(s), 23 Warning(s)`。构建成功不等于功能验证通过；烧录后仍需检查传感器通道、FPGA 地址映射、线长零点和机器人坐标转换。

## 标定流程

一台设备至少需要保证以下参数成套一致：

```text
锚点几何 + PULLEY_PER_CODE + 三根外部线长 + 手眼矩阵
```

推荐流程：

1. 初始化姿态传感器，确认三路线长通道和实际 L1/L2/L3 一致。
2. 测量或求解三根外部线长，并写入 FPGA 的外部线长寄存器。
3. 在机器人工作空间内采集标定点。姿态标定使用固定位置、不同姿态的点；位置标定使用固定姿态、不同位置的点。
4. 运行 `calibrate_ppc.m` 或 `calibrate_anchors.m`，检查每根线的残差、位置 RMS、最差点和参数有效性。
5. 将拟采用的 PPC、锚点和外部线长作为同一组参数烧录，禁止混用不同标定批次的数据。
6. 在标定体积内和体积边缘复测，并记录残余误差。

外部线长不能只依赖手工测量。`calibrate_anchors.m` 可以利用机器人位置与三路线长联合求解外部线长，但外部线长的公共偏移与锚点尺度近似不可辨识，因此必须固定一个物理基准，或约束三根线长的相对关系。

## 实测精度

2026 年 10 月某次出厂标定记录得到的结果如下。这些数据用于说明当前硬件的能力边界，不是对所有设备的性能保证。

| 指标 | 实测结果 |
| --- | --- |
| 标定体积内位置误差 | 约 2.0～2.4 mm RMS，最差点约 3.5 mm |
| 标定矩阵平移向量重复性 | 约 0.5 mm |
| 坐标重复性 | 约 1 mm |
| 标定体积外推约 60 mm | 约 6 mm |
| 静止线长噪声 | 峰值小于 0.04 mm |

误差下限主要受机械结构限制：三锚点间距约 140 mm，工作距离约 1420 mm，GDOP 约为 10～11。一个约 0.049 mm 的编码器计数在坐标空间中会放大到约 0.5～0.9 mm，因此继续压缩误差需要扩大锚点基线、提高机械重复性或增加标定体积，不能只继续调整软件参数。

## 已知限制

- 当前 `Sensor_CalcLength()` 使用上一周期的 `code_raw` 计算 `code_diff`，长度更新存在一帧滞后。
- 代码中的 10 mm 最小长度保护会先赋值，随后被长度滤波器覆盖；不要将该分支视为严格的死区实现。
- TIMER2 当前按 168 MHz 时钟计算 200 Hz 参数。若主系统时钟不是 168 MHz，必须重新核对分频和周期。
- FPGA 地址 `0x2C`～`0x31` 的注释仍写着“0.001° 定点数”，但当前源码实际通过 `union` 读取 IEEE-754 浮点数，并交换 Roll/Pitch 以适配 IMU 安装方向。维护时应以当前代码和联调结果为准。
- 历史生产中出现过 L1/L3 通道反接，曾导致整机误差超过 300 mm。通道对应性必须全检。
- IMU 的部分样本存在 yaw 随位置漂移及小角度倾转耦合问题，会经过力臂放大为整机位置误差。
- 部分历史 `.c`、`.h` 文件使用 GB18030/GBK 编码。GitHub 上可能显示乱码，建议后续统一转换为 UTF-8。

## 关键源码

- `User/main.c`：应用入口、USB 初始化及主循环
- `Projects/MDK-ARM/pull_wire_position.c`：线长、定位、姿态、FPGA 读写
- `Projects/MDK-ARM/pull_wire_position.h`：地址、比例和算法参数
- `Drivers/BSP/FMC/fmc_parallel.c`：FPGA 并行总线测试与访问
- `Middlewares/USB/GD32F4xx_usb_library/device/class/cdc/Source/cdc_acm_core.c`：USB CDC 和 XMODEM-CRC
- `calibrate_ppc.m`：比例系数标定
- `calibrate_anchors.m`：锚点、比例系数和外部线长联合标定
- `calibration_core.c`：坐标系变换和手眼矩阵辅助实现

更完整的公式、寄存器映射、标定模型和误差链路见 [技术原理与实现](docs/技术原理与实现.md)。

## 使用前检查

- 拉线通道编号与实际 L1/L2/L3 一致
- FPGA 写入的外部线长与上位机、标定工具使用值一致
- `PULLEY_PER_CODE` 与生成标定 XML 时固件使用的值一致
- 锚点参数、矩阵和外部线长属于同一标定批次
- 机器人工具坐标、IMU 安装方向和力臂补偿方向一致
- 标定后在机器人真实坐标中复测，而不是只查看算法内部残差

## 许可证

当前仓库未声明开源许可证。公开发布或允许第三方使用前，应补充明确的项目许可和第三方代码许可说明。
