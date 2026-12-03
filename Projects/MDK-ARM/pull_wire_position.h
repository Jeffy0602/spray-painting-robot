#ifndef PULL_WIRE_POSITION_H
#define PULL_WIRE_POSITION_H

#include "gd32f4xx.h"
#include <stdint.h>
#include <math.h>

/**************************硬件配置宏（匹配FMC并行总线+FPGA地址规则）**************************/
#define FMC_BASE_ADDR          (0x64000000UL)  // 对应Region1（添加UL避免溢出）
#define FPGA_ADDR_SENSOR_L(n)  (0x20 + 2*(n))  
#define FPGA_ADDR_SENSOR_H(n)  (0x21 + 2*(n))  
#define FPGA_ADDR_POS_L(n)     (0x00 + 2*(n))  
#define FPGA_ADDR_POS_H(n)     (0x01 + 2*(n))  
#define FPGA_ADDR_EXTL(n)      (0x29 + (n))
#define EXT_LEN_SCALE          10.0f 

#define FPGA_ADDR_LEN1_WRITE   0x09    // 线长 L1 回写
#define FPGA_ADDR_LEN2_WRITE   0x0A    // 线长 L2 回写
#define FPGA_ADDR_LEN3_WRITE   0x0B    // 线长 L3 回写

// 可读区域（0x20-0xFF）2026.8.5 适配汉威、屏蔽之前维特
//维特：
//#define FPGA_ADDR_ROLL_READ    0x26    
//#define FPGA_ADDR_PITCH_READ   0x27    
//#define FPGA_ADDR_YAW_READ     0x28    

//汉威：
// 可读区域（0x20-0xFF）
// 旧16位姿态（保留，如果有旧示教器需要兼容）
#define FPGA_ADDR_ROLL_READ_OLD   0x26    
#define FPGA_ADDR_PITCH_READ_OLD  0x27    
#define FPGA_ADDR_YAW_READ_OLD    0x28    
// 新32位姿态（单位0.001°，地址0x2C-0x31）
#define FPGA_ADDR_ROLL_READ_L     0x2C   // Roll 低16位
#define FPGA_ADDR_ROLL_READ_H     0x2D   // Roll 高16位
#define FPGA_ADDR_PITCH_READ_L    0x2E   // Pitch 低16位
#define FPGA_ADDR_PITCH_READ_H    0x2F   // Pitch 高16位
#define FPGA_ADDR_YAW_READ_L      0x30   // Yaw 低16位
#define FPGA_ADDR_YAW_READ_H      0x31   // Yaw 高16位

// 拉线传感器外部长度（0x29-0x2B保持不变）
#define FPGA_ADDR_EXTL(n)          (0x29 + (n))

// 可写区域（0-0x1F）
#define FPGA_ADDR_ROLL_WRITE   0x06    
#define FPGA_ADDR_PITCH_WRITE  0x07    
#define FPGA_ADDR_YAW_WRITE    0x08    



// 定时器配置（200Hz=5ms，基于TIMER2，32位定时器）
#define TIMER_DEV              TIMER2
#define TIMER_CLK              RCU_TIMER2
#define TIMER_IRQn             TIMER2_IRQn
#define TIMER_PRIORITY         2       // 中优先级

/**************************传感器与算法参数**************************/
#define SENSOR_NUM              3
#define SQRT3           1.7320508f      
#define SENSOR_SIDE_L   140.0f          //理论传感器间距
/* 出厂标定得到的锚点几何（由calibrate_anchors.m 输出）
 * 出厂图纸值: 121.243556 / 70.0000 / 70.0000
 * A1=(-DX,0,0)  A2=(0,+DY,0)  A3=(0,-DZ,0)          */
//#define ANCHOR_DX   120.6724
//#define ANCHOR_DY   70.0413
//#define ANCHOR_DZ   69.0694
#define ANCHOR_DX   121.3332
#define ANCHOR_DY   70.3001
#define ANCHOR_DZ   70.0957
#define PULLEY_PER_CODE   0.0491490
//------------------------------------------------------------------------
//内部坐标原点在BC中点，B到C为y轴方向，右手法则
//#define PULLEY_PER_CODE        (200.0f / 1024.0f)  // 每编码值对应长度：轮周长(200mm)/单圈分辨率(1024)
//#define PULLEY_PER_CODE        (200.0f / 4096.0f)  // 每编码值对应长度：轮周长(200mm)/单圈分辨率(4096)
//#define PULLEY_PER_CODE        0.0493916  //初始参考值
//#define PULLEY_PER_CODE          0.0492480
#define MAX_VALID_CODE         (100000U)          // 最大有效编码值（适配4096分辨率）
//#define MAX_VALID_CODE         (40000U)          // 最大有效编码值（7米对应35840，留余量）
#define COORD_SCALE            10.0f             // 坐标转换系数（mm → 0.1mm）
#define MIN_VALID_LENGTH       (10.0f)           // 最小有效长度（避免拉线未拉出时的计算误差）
#define MAX_VALID_LENGTH       (3000.0f) 

//窗口越大，数据越平滑，反应变慢
#define FILTER_WINDOW     10  //坐标、姿态滤波窗口大小
#define LEN_FILTER_WINDOW  5    // 拉线长度滤波窗口（较小，减小示教时延）

/**************************位置数据结构（匹配32位数据逻辑）**************************/
typedef struct {
    uint32_t code_raw;       
    uint32_t code_base;  
    uint32_t code_diff; //新增，拉出的静脉冲数	
    float length;            
	  float length_ext;        
	  float length_total;      
} SensorData_T;

typedef struct {
    float px, py, pz;        
    uint32_t px_01mm;  //回传坐标（0.1mm单位，32位完整值）
    uint32_t py_01mm;
    uint32_t pz_01mm;
    uint8_t calc_ok;         
} PositionData_T;

typedef struct {
    uint16_t roll_raw;     
    uint16_t pitch_raw;    
    uint16_t yaw_raw;      
    float roll_angle;      
    float pitch_angle;     
    float yaw_angle;       
} AttitudeData_T;

//添加volatile，避免编译器优化中断与main的共享变量
extern volatile SensorData_T g_sensor[SENSOR_NUM];
extern volatile PositionData_T g_position;
extern volatile AttitudeData_T g_attitude;

/**************************函数接口**************************/

void EXMC_Init(void);                
void Timer_200Hz_Init(void);         // 200Hz定时器初始化
uint8_t Sensor_CalibrateBase(void);  // 传感器基准值校准
void TIMER2_IRQHandler(void);        // 定时器中断服务函数（外部需声明为中断入口）

#endif 
