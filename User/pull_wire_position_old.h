#ifndef PULL_WIRE_POSITION_H
#define PULL_WIRE_POSITION_H

#include "gd32f4xx.h"
#include <stdint.h>
#include <math.h>

/**************************硬件配置宏（匹配FMC并行总线+FPGA地址规则）**************************/
#define FMC_BASE_ADDR          (0x64000000UL)  // 对应Region1（添加UL避免溢出）
#define FPGA_ADDR_SENSOR_L(n)  (0x20 + 2*(n))  // 传感器n低16位地址：n=0→0x20, n=1→0x22, n=2→0x24
#define FPGA_ADDR_SENSOR_H(n)  (0x21 + 2*(n))  // 传感器n高16位地址：n=0→0x21, n=1→0x23, n=2→0x25
#define FPGA_ADDR_POS_L(n)     (0x00 + 2*(n))  // 坐标n低16位地址：n=0(Px)→0x00, n=1(Py)→0x02, n=2(Pz)→0x04
#define FPGA_ADDR_POS_H(n)     (0x01 + 2*(n))  // 坐标n高16位地址：n=0(Px)→0x01, n=1(Py)→0x03, n=2(Pz)→0x05
// 可读区域（0x20-0xFF）
#define FPGA_ADDR_ROLL_READ    0x26    // 滚转角16位原始值
#define FPGA_ADDR_PITCH_READ   0x27    // 俯仰角16位原始值
#define FPGA_ADDR_YAW_READ     0x28    // 航向角16位原始值
// 可写区域（0-0x1F）
#define FPGA_ADDR_ROLL_WRITE   0x06    // 滚转角回传地址
#define FPGA_ADDR_PITCH_WRITE  0x07    // 俯仰角回传地址
#define FPGA_ADDR_YAW_WRITE    0x08    // 航向角回传地址

// 定时器配置（100Hz=10ms，基于TIMER2，32位定时器）
#define TIMER_DEV              TIMER2
#define TIMER_CLK              RCU_TIMER2
#define TIMER_IRQn             TIMER2_IRQn
#define TIMER_PRIORITY         2       // 中优先级（避免抢占核心中断）

/**************************传感器与算法参数**************************/
#define SENSOR_NUM              3
#define SQRT3           1.7320508f      // 根号3的值
#define SENSOR_SIDE_L   150.0f          // 传感器间距 L = 150mm
// 传感器安装坐标）
//#define SENSOR1_X              (-129.9038f)  // -√3/2 * 150（等边三角形顶点X）
//#define SENSOR1_Y              (0.0f)         
//#define SENSOR1_Z              (100.0f)        //100mm
//#define SENSOR2_X              (0.0f)         
//#define SENSOR2_Y              (75.0f)        
//#define SENSOR2_Z              (100.0f)        //100mm
//#define SENSOR3_X              (0.0f)         
//#define SENSOR3_Y              (-75.0f)      
//#define SENSOR3_Z              (100.0f)        //100mm

#define PULLEY_PER_CODE        (200.0f / 1024.0f)  // 每编码值对应长度：轮周长(200mm)/单圈分辨率(1024)
#define MAX_VALID_CODE         (40000U)          // 最大有效编码值（7米对应35840，留余量）
#define COORD_SCALE            10.0f             // 坐标转换系数（mm → 0.1mm）
#define MIN_VALID_LENGTH       (10.0f)           // 最小有效长度（避免拉线未拉出时的计算误差）
#define MAX_VALID_LENGTH       (3000.0f)         // 最大有效长度（3米）
/**************************位置数据结构（匹配32位数据逻辑）**************************/
typedef struct {
    uint32_t code_raw;       // 32位原始编码值（低16位+高16位组合）
    uint32_t code_base;      // 32位基准编码值（校准用）
    float length;            // 拉线长度（mm，范围：MIN~MAX_VALID_LENGTH）
} SensorData_T;

typedef struct {
    float px, py, pz;        // 空间坐标（mm，3D解算结果）
    uint32_t px_01mm;        // 回传坐标（0.1mm单位，32位完整值）
    uint32_t py_01mm;
    uint32_t pz_01mm;
    uint8_t calc_ok;         // 计算状态标记（0=失败，1=成功）
} PositionData_T;

typedef struct {
    uint16_t roll_raw;     // 0x26读取的16位原始值
    uint16_t pitch_raw;    // 0x27读取的16位原始值
    uint16_t yaw_raw;      // 0x28读取的16位原始值
    float roll_angle;      // 计算后的滚转角（单位：°）RX
    float pitch_angle;     // 计算后的俯仰角（单位：°）RY
    float yaw_angle;       // 计算后的航向角（单位：°）RZ
} AttitudeData_T;

// 添加volatile，避免编译器优化中断与main的共享变量
extern volatile SensorData_T g_sensor[SENSOR_NUM];
extern volatile PositionData_T g_position;
extern volatile AttitudeData_T g_attitude; 
/**************************函数接口**************************/
void EXMC_Init(void);                // EXMC并行总线初始化
void Timer_100Hz_Init(void);         // 100Hz定时器初始化
uint8_t Sensor_CalibrateBase(void);  // 传感器基准值校准
void TIMER2_IRQHandler(void);        // 定时器中断服务函数（外部需声明为中断入口）

#endif // PULL_WIRE_POSITION_H
