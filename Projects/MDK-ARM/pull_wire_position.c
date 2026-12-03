#include "pull_wire_position.h"
#include "gd32f4xx_exmc.h"
#include "gd32f4xx_gpio.h"
#include "gd32f4xx_rcu.h"
#include "fmc_parallel.h" 
#include <math.h>
#include <stdint.h>
#include <stdlib.h> 
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define DEG_TO_RAD  (M_PI / 180.0f)
#define RAD_TO_DEG  (180.0f / M_PI)
/************************** 全局变量 **************************/
volatile SensorData_T g_sensor[SENSOR_NUM];
volatile PositionData_T g_position;
volatile AttitudeData_T g_attitude;

// === 调试变量（全局，可在Watch中观察）===
// ========== 调试变量（用于 Watch 窗口观察原始读取值）==========
//volatile uint16_t debug_roll_l = 0;
//volatile uint16_t debug_roll_h = 0;
//volatile uint16_t debug_pitch_l = 0;
//volatile uint16_t debug_pitch_h = 0;
//volatile uint16_t debug_yaw_l = 0;
//volatile uint16_t debug_yaw_h = 0;
//volatile int32_t debug_roll_32 = 0;
//volatile int32_t debug_pitch_32 = 0;
//volatile int32_t debug_yaw_32 = 0;
/************************** 函数声明 **************************/
static uint16_t fmc_read_halfword(uint32_t addr);
static void fmc_write_halfword(uint32_t addr, uint16_t data);
//static uint8_t Position_Calc(void);
static uint8_t FPGA_WritePosition(void);

/************************** EXMC初始化函数（匹配FMC并行总线配置） **************************/
void EXMC_Init(void) {
    exmc_norsram_parameter_struct nor_init_struct;
    exmc_norsram_timing_parameter_struct nor_timing_init_struct;
    
    /*使能时钟 */
    rcu_periph_clock_enable(RCU_EXMC);
    rcu_periph_clock_enable(RCU_GPIOD);
    rcu_periph_clock_enable(RCU_GPIOE);
    rcu_periph_clock_enable(RCU_GPIOF);
    rcu_periph_clock_enable(RCU_GPIOG);
    
    /*GPIO配置（FMC总线）*/
    // D0-D1 (PD14-15)
    gpio_af_set(GPIOD, GPIO_AF_12, GPIO_PIN_14 | GPIO_PIN_15);
    gpio_mode_set(GPIOD, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_14 | GPIO_PIN_15);
    gpio_output_options_set(GPIOD, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_14 | GPIO_PIN_15);
    
    // D2-D3 (PD0-1)
    gpio_af_set(GPIOD, GPIO_AF_12, GPIO_PIN_0 | GPIO_PIN_1);
    gpio_mode_set(GPIOD, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_0 | GPIO_PIN_1);
    gpio_output_options_set(GPIOD, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_0 | GPIO_PIN_1);
    
    // D4-D12 (PE7-15)
    gpio_af_set(GPIOE, GPIO_AF_12, GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 |
                                    GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    gpio_mode_set(GPIOE, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 |
                                                        GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    gpio_output_options_set(GPIOE, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 |
                                                                      GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);

    // D13-D15 (PD8-10)
    gpio_af_set(GPIOD, GPIO_AF_12, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10);
    gpio_mode_set(GPIOD, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10);
    gpio_output_options_set(GPIOD, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10);
    
    // 地址线A0-A15
    // A0-A5 (PF0-5)
    gpio_af_set(GPIOF, GPIO_AF_12, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5);
    gpio_mode_set(GPIOF, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5);
    gpio_output_options_set(GPIOF, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5);
    
    // A6-A9 (PF12-15)
    gpio_af_set(GPIOF, GPIO_AF_12, GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    gpio_mode_set(GPIOF, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    gpio_output_options_set(GPIOF, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    
    // A10-A15 (PG0-5)
    gpio_af_set(GPIOG, GPIO_AF_12, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5);
    gpio_mode_set(GPIOG, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5);
    gpio_output_options_set(GPIOG, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5);
    
    // 控制信号（NOE/PD4、NWE/PD5、NE1/PG9）
    gpio_af_set(GPIOD, GPIO_AF_12, GPIO_PIN_4 | GPIO_PIN_5);
    gpio_mode_set(GPIOD, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_4 | GPIO_PIN_5);
    gpio_output_options_set(GPIOD, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_4 | GPIO_PIN_5);
    gpio_af_set(GPIOG, GPIO_AF_12, GPIO_PIN_9);
    gpio_mode_set(GPIOG, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_9);
    gpio_output_options_set(GPIOG, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_9);

    /*  时序配置（适配FPGA） */
    nor_timing_init_struct.asyn_access_mode = EXMC_ACCESS_MODE_A;
    nor_timing_init_struct.syn_data_latency = EXMC_DATALAT_2_CLK;
    nor_timing_init_struct.syn_clk_division = EXMC_SYN_CLOCK_RATIO_2_CLK;
    nor_timing_init_struct.bus_latency = 2;
    nor_timing_init_struct.asyn_data_setuptime = 8;
    nor_timing_init_struct.asyn_address_holdtime = 4;
    nor_timing_init_struct.asyn_address_setuptime = 3;
    
    /*  EXMC参数配置（Region2对应0x64000000） */
    nor_init_struct.norsram_region = EXMC_BANK0_NORSRAM_REGION1;
    nor_init_struct.write_mode = EXMC_ASYN_WRITE;
    nor_init_struct.extended_mode = DISABLE;
    nor_init_struct.asyn_wait = DISABLE;
    nor_init_struct.nwait_signal = DISABLE;
    nor_init_struct.memory_write = ENABLE;
    nor_init_struct.nwait_config = EXMC_NWAIT_CONFIG_BEFORE;
    nor_init_struct.wrap_burst_mode = DISABLE;
    nor_init_struct.nwait_polarity = EXMC_NWAIT_POLARITY_LOW;
    nor_init_struct.burst_mode = DISABLE;
    nor_init_struct.databus_width = EXMC_NOR_DATABUS_WIDTH_16B;
    nor_init_struct.memory_type = EXMC_MEMORY_TYPE_SRAM;
    nor_init_struct.address_data_mux = DISABLE;
    nor_init_struct.read_write_timing = &nor_timing_init_struct;
    nor_init_struct.write_timing = &nor_timing_init_struct;
    
    /*  初始化并使能EXMC */
    exmc_norsram_init(&nor_init_struct);
    exmc_norsram_enable(EXMC_BANK0_NORSRAM_REGION1);
}


/************************** 200Hz定时器初始化函数 **************************/
void Timer_200Hz_Init(void) {
    timer_parameter_struct timer_initpara;

    // 使能时钟+中断
    rcu_periph_clock_enable(TIMER_CLK);
    nvic_irq_enable(TIMER_IRQn, TIMER_PRIORITY, 0);
  
    // 配置定时器（168MHz→100kHz预分频→200Hz周期）
    timer_deinit(TIMER_DEV);
    timer_struct_para_init(&timer_initpara);
    timer_initpara.prescaler = 1679;    // 168MHz/(1679+1)=100kHz
    timer_initpara.alignedmode = TIMER_COUNTER_EDGE;
    timer_initpara.counterdirection = TIMER_COUNTER_UP;
    timer_initpara.period = 499;        // 100kHz/(499+1)=200Hz
    timer_initpara.clockdivision = TIMER_CKDIV_DIV1;
    timer_initpara.repetitioncounter = 0;
    timer_init(TIMER_DEV, &timer_initpara);

    // 使能中断+启动定时器
    timer_interrupt_enable(TIMER_DEV, TIMER_INT_UP);
    timer_enable(TIMER_DEV);
}

/************************** 传感器基准值校准（读取32位基准值） **************************/
uint8_t Sensor_CalibrateBase(void) {
    uint8_t i;
    uint16_t addr_low, addr_high;
    uint32_t code_base;

    delay_ms(100); 

    for (i = 0; i < SENSOR_NUM; i++) {
        // 匹配传感器对应的高低地址（Sensor1=0x20+0x21，Sensor2=0x22+0x23，Sensor3=0x24+0x25）
        switch(i) {
            case 0: addr_low=0x20; addr_high=0x21; break;
            case 1: addr_low=0x22; addr_high=0x23; break;
            case 2: addr_low=0x24; addr_high=0x25; break;
//					case 0: addr_low=0x24; addr_high=0x25; break;
//          case 1: addr_low=0x22; addr_high=0x23; break;
//          case 2: addr_low=0x20; addr_high=0x21; break;
//此套设备L1、L3数据相反异常，因此互换地址↑
            default: return 1;
          }

//        code_base = ((uint32_t)fmc_read_halfword(addr_high) << 16) | fmc_read_halfword(addr_low);

//        // 基准值有效性检查
//        if (code_base >= MAX_VALID_CODE) {
//            return 1; 
//        }
        g_sensor[i].code_base = 10;
    }
    return 0; 
}

/************************** FMC读半字（16位） **************************/
static uint16_t fmc_read_halfword(uint32_t addr) {
    if (addr > 0x1000) return 0;
    return *(volatile uint16_t*)(FMC_BASE_ADDR + (addr << 1)); // 地址转字节偏移
}

/**************************FMC写半字（16位）**************************/
static void fmc_write_halfword(uint32_t addr, uint16_t data) {
    if (addr > 0x1000) return;
    *(volatile uint16_t*)(FMC_BASE_ADDR + (addr << 1)) = data;
}

/************************** 传感器长度计算 **************************/
//测试使用
//int32_t id1_length;
//int32_t id2_length;
//int32_t id3_length;
int32_t id1_code_diff;
int32_t id2_code_diff;
int32_t id3_code_diff;
static uint8_t Sensor_CalcLength(uint8_t sensor_idx) {
//	float r1 = g_sensor[0].length;
//  float r2 = g_sensor[1].length;
//  float r3 = g_sensor[2].length;
//  id1_length = r1;
//	id2_length = r2;
//	id3_length = r3;
		id1_code_diff = g_sensor[0].code_diff;
		id2_code_diff = g_sensor[1].code_diff;
	  id3_code_diff = g_sensor[2].code_diff;
    uint16_t addr_low, addr_high;
	  uint16_t ext_addr;   //读线长地址
    uint32_t ext_len_raw;                 
    uint32_t code_raw;

    // 匹配地址
    switch(sensor_idx) {
        case 0: addr_low=0x20; addr_high=0x21; break;
        case 1: addr_low=0x22; addr_high=0x23; break;
			  case 2: addr_low=0x24; addr_high=0x25; break;
//			case 0: addr_low=0x24; addr_high=0x25; break;
//      case 1: addr_low=0x22; addr_high=0x23; break;
//      case 2: addr_low=0x20; addr_high=0x21; break;
//需排查拉线传感器数据是否能对上
        default: return 1; 
    }
    
    // 读取传感器自身编码
    code_raw = (((uint32_t)fmc_read_halfword(addr_high) << 16) | fmc_read_halfword(addr_low));
    
    if (code_raw >= MAX_VALID_CODE) return 1; 
    // --修改--计算拉出的净码盘值（脉冲数），并存入结构体
    g_sensor[sensor_idx].code_diff = abs((int32_t)g_sensor[sensor_idx].code_raw - (int32_t)g_sensor[sensor_idx].code_base);
    
    // 用码盘值计算长度
    float temp_sensor_len = (float)g_sensor[sensor_idx].code_diff * PULLEY_PER_CODE;
		    

    g_sensor[sensor_idx].code_raw = code_raw;

//    // 计算自身拉出长度 (mm)
//    uint32_t code_diff = abs((int32_t)g_sensor[sensor_idx].code_raw - (int32_t)g_sensor[sensor_idx].code_base);
//    //g_sensor[sensor_idx].length = (float)code_diff * PULLEY_PER_CODE;
//		float temp_sensor_len = (float)code_diff * PULLEY_PER_CODE;
		
		//死区处理
    if (temp_sensor_len < 10.0f) {
        g_sensor[sensor_idx].length = 10.0f;
	   	} else {
        g_sensor[sensor_idx].length = temp_sensor_len;
      }
// ----test begin 拉线长度滑动平均滤波（小窗口，按传感器分开）----
    static double buf_len[SENSOR_NUM][LEN_FILTER_WINDOW] = {0};
    static double sum_len[SENSOR_NUM] = {0};
    static uint16_t len_idx[SENSOR_NUM] = {0};
    static uint16_t len_count[SENSOR_NUM] = {0};
    static uint8_t  len_filled[SENSOR_NUM] = {0};

    {
        double raw = (double)temp_sensor_len;
        uint16_t k = len_idx[sensor_idx];

        if (len_filled[sensor_idx]) {
            sum_len[sensor_idx] += raw - buf_len[sensor_idx][k];
            buf_len[sensor_idx][k] = raw;
        } else {
            buf_len[sensor_idx][k] = raw;
            sum_len[sensor_idx] += raw;
            len_count[sensor_idx]++;
            if (len_count[sensor_idx] >= LEN_FILTER_WINDOW) {
                len_filled[sensor_idx] = 1;
            }
        }

        len_idx[sensor_idx]++;
        if (len_idx[sensor_idx] >= LEN_FILTER_WINDOW) {
            len_idx[sensor_idx] = 0;
            // 周期重算，防 double 累加漂移
            sum_len[sensor_idx] = 0.0;
            for (int j = 0; j < LEN_FILTER_WINDOW; j++) {
                sum_len[sensor_idx] += buf_len[sensor_idx][j];
            }
        }

        double divisor = len_filled[sensor_idx] ? (double)LEN_FILTER_WINDOW
                                                : (double)len_count[sensor_idx];
        g_sensor[sensor_idx].length = (float)(sum_len[sensor_idx] / divisor);
    }
//test end------------------------------------------------------
    ext_addr = FPGA_ADDR_EXTL(sensor_idx);
    
    //直接读一个半字(HalfWord)
    ext_len_raw = fmc_read_halfword(ext_addr);
    // 原始值(uint16) -> 浮点数(mm)
    // 例如：读到 3950，除以 10.0 => 395.0mm
    g_sensor[sensor_idx].length_ext = (float)ext_len_raw / EXT_LEN_SCALE;
    g_sensor[sensor_idx].length_total = g_sensor[sensor_idx].length + g_sensor[sensor_idx].length_ext;

    //范围检查 
    if (g_sensor[sensor_idx].length_total < MIN_VALID_LENGTH || g_sensor[sensor_idx].length_total > 8000.0f) {
        return 1; 
    }
    return 0; 
}

/************************** 姿态读取与计算（向量平均滤波、适配维特） **************************/
//static uint8_t Attitude_ReadAndCalc(void) {
//    g_attitude.roll_raw  = fmc_read_halfword(FPGA_ADDR_ROLL_READ);
//    g_attitude.pitch_raw = fmc_read_halfword(FPGA_ADDR_PITCH_READ);
//    g_attitude.yaw_raw   = fmc_read_halfword(FPGA_ADDR_YAW_READ);

//    float roll_now  = ((float)(int16_t)g_attitude.roll_raw  / 32768.0f) * 180.0f;
//    float pitch_now = ((float)(int16_t)g_attitude.pitch_raw / 32768.0f) * 180.0f;
//    float yaw_now   = ((float)(int16_t)g_attitude.yaw_raw   / 32768.0f) * 180.0f;
//    // 向量平均滤波 (解决 Yaw 轴 180 度跳变问题的核心)
//    // 原理：Avg(179, -179) -> Linear=0 (错) -> Vector=180 (对)
//    // 静态缓冲区：存 sin 和 cos 值
//    static float buf_sin_r[FILTER_WINDOW] = {0}, buf_cos_r[FILTER_WINDOW] = {0};
//    static float buf_sin_p[FILTER_WINDOW] = {0}, buf_cos_p[FILTER_WINDOW] = {0};
//    static float buf_sin_y[FILTER_WINDOW] = {0}, buf_cos_y[FILTER_WINDOW] = {0};
//    
//    // 累加器 (使用 double 防止精度丢失)
//    static double sum_sin_r = 0, sum_cos_r = 0;
//    static double sum_sin_p = 0, sum_cos_p = 0;
//    static double sum_sin_y = 0, sum_cos_y = 0;
//    
//    static uint16_t idx = 0;
//    static uint16_t count = 0;
//    
//    float sr = sinf(roll_now * DEG_TO_RAD); float cr = cosf(roll_now * DEG_TO_RAD);
//    float sp = sinf(pitch_now * DEG_TO_RAD); float cp = cosf(pitch_now * DEG_TO_RAD);
//    float sy = sinf(yaw_now * DEG_TO_RAD);   float cy = cosf(yaw_now * DEG_TO_RAD);
//    
//    // --- 滑动窗口更新逻辑 ---
//    if (count < FILTER_WINDOW) {
//        // 初始化阶段
//        buf_sin_r[idx] = sr; buf_cos_r[idx] = cr;
//        buf_sin_p[idx] = sp; buf_cos_p[idx] = cp;
//        buf_sin_y[idx] = sy; buf_cos_y[idx] = cy;
//        
//        sum_sin_r += sr; sum_cos_r += cr;
//        sum_sin_p += sp; sum_cos_p += cp;
//        sum_sin_y += sy; sum_cos_y += cy;
//        
//        count++;
//    } else {
//        // 减旧加新
//        sum_sin_r += (sr - buf_sin_r[idx]); sum_cos_r += (cr - buf_cos_r[idx]);
//        sum_sin_p += (sp - buf_sin_p[idx]); sum_cos_p += (cp - buf_cos_p[idx]);
//        sum_sin_y += (sy - buf_sin_y[idx]); sum_cos_y += (cy - buf_cos_y[idx]);

//        // 更新缓冲区
//        buf_sin_r[idx] = sr; buf_cos_r[idx] = cr;
//        buf_sin_p[idx] = sp; buf_cos_p[idx] = cp;
//        buf_sin_y[idx] = sy; buf_cos_y[idx] = cy;
//    }
//    
//    idx++;
//    if (idx >= FILTER_WINDOW) idx = 0;

//    // 利用 atan2(sum_sin, sum_cos) 自动处理象限和符号
//    g_attitude.roll_angle  = atan2f((float)sum_sin_r, (float)sum_cos_r) * RAD_TO_DEG;
//    g_attitude.pitch_angle = atan2f((float)sum_sin_p, (float)sum_cos_p) * RAD_TO_DEG;
//    g_attitude.yaw_angle   = atan2f((float)sum_sin_y, (float)sum_cos_y) * RAD_TO_DEG;

//    return 0;
//}
//适配超核电子HI14M0
static uint8_t Attitude_ReadAndCalc(void) {

	    // 从新地址 0x2C~0x31 读取 32 位数据（小端）
    uint32_t roll_l = fmc_read_halfword(0x2C);
    uint32_t roll_h = fmc_read_halfword(0x2D);
    int32_t roll_mdeg = (int32_t)((roll_h << 16) | roll_l);
    
    uint32_t pitch_l = fmc_read_halfword(0x2E);
    uint32_t pitch_h = fmc_read_halfword(0x2F);
    int32_t pitch_mdeg = (int32_t)((pitch_h << 16) | pitch_l);
    
    uint32_t yaw_l = fmc_read_halfword(0x30);
    uint32_t yaw_h = fmc_read_halfword(0x31);
    int32_t yaw_mdeg = (int32_t)((yaw_h << 16) | yaw_l);
    
//调试
//    debug_roll_l = (uint16_t)roll_l;
//    debug_roll_h = (uint16_t)roll_h;
//    debug_pitch_l = (uint16_t)pitch_l;
//    debug_pitch_h = (uint16_t)pitch_h;
//    debug_yaw_l = (uint16_t)yaw_l;
//    debug_yaw_h = (uint16_t)yaw_h;
//    debug_roll_32 = roll_mdeg;
//    debug_pitch_32 = pitch_mdeg;
//    debug_yaw_32 = yaw_mdeg;
    
    // 转换为浮点度数
//    float roll_now  = -(float)roll_mdeg / 1000.0f;
//    float pitch_now = (float)pitch_mdeg / 1000.0f;
//    float yaw_now   = (float)yaw_mdeg / 1000.0f;
    union { uint32_t u; float f; } r, p, y;
//debug_roll_l = (uint16_t)roll_l;
//debug_roll_h = (uint16_t)roll_h;
//debug_pitch = ()
    r.u = ((uint32_t)fmc_read_halfword(0x2D) << 16) | fmc_read_halfword(0x2C);
    p.u = ((uint32_t)fmc_read_halfword(0x2F) << 16) | fmc_read_halfword(0x2E);
    y.u = ((uint32_t)fmc_read_halfword(0x31) << 16) | fmc_read_halfword(0x30);
//roll-pitch相反适配超核
    float roll_now  = p.f;   // 直接就是°
    float pitch_now = r.f;
    float yaw_now   = y.f;
		 if (!isfinite(roll_now) || !isfinite(pitch_now) || !isfinite(yaw_now)) {
        return 0;
    }
		
    // ========== 以下原滤波逻辑不变 ==========
    static float buf_sin_r[FILTER_WINDOW] = {0}, buf_cos_r[FILTER_WINDOW] = {0};
    static float buf_sin_p[FILTER_WINDOW] = {0}, buf_cos_p[FILTER_WINDOW] = {0};
    static float buf_sin_y[FILTER_WINDOW] = {0}, buf_cos_y[FILTER_WINDOW] = {0};
    
    static double sum_sin_r = 0, sum_cos_r = 0;
    static double sum_sin_p = 0, sum_cos_p = 0;
    static double sum_sin_y = 0, sum_cos_y = 0;
    
    static uint16_t idx = 0;
    static uint16_t count = 0;
    
    float sr = sinf(roll_now * DEG_TO_RAD); float cr = cosf(roll_now * DEG_TO_RAD);
    float sp = sinf(pitch_now * DEG_TO_RAD); float cp = cosf(pitch_now * DEG_TO_RAD);
    float sy = sinf(yaw_now * DEG_TO_RAD);   float cy = cosf(yaw_now * DEG_TO_RAD);
    
    if (count < FILTER_WINDOW) {
        buf_sin_r[idx] = sr; buf_cos_r[idx] = cr;
        buf_sin_p[idx] = sp; buf_cos_p[idx] = cp;
        buf_sin_y[idx] = sy; buf_cos_y[idx] = cy;
        
        sum_sin_r += sr; sum_cos_r += cr;
        sum_sin_p += sp; sum_cos_p += cp;
        sum_sin_y += sy; sum_cos_y += cy;
        count++;
    } else {
        sum_sin_r += (sr - buf_sin_r[idx]); sum_cos_r += (cr - buf_cos_r[idx]);
        sum_sin_p += (sp - buf_sin_p[idx]); sum_cos_p += (cp - buf_cos_p[idx]);
        sum_sin_y += (sy - buf_sin_y[idx]); sum_cos_y += (cy - buf_cos_y[idx]);

        buf_sin_r[idx] = sr; buf_cos_r[idx] = cr;
        buf_sin_p[idx] = sp; buf_cos_p[idx] = cp;
        buf_sin_y[idx] = sy; buf_cos_y[idx] = cy;
    }
    
    idx++;
    if (idx >= FILTER_WINDOW) idx = 0;

    g_attitude.roll_angle  = atan2f((float)sum_sin_r, (float)sum_cos_r) * RAD_TO_DEG;
    g_attitude.pitch_angle = atan2f((float)sum_sin_p, (float)sum_cos_p) * RAD_TO_DEG;
    g_attitude.yaw_angle   = atan2f((float)sum_sin_y, (float)sum_cos_y) * RAD_TO_DEG;
   // === 直接赋值，跳过滤波 ===
//    g_attitude.roll_angle  = roll_now;
//    g_attitude.pitch_angle = pitch_now;
//    g_attitude.yaw_angle   = yaw_now;
    return 0;
}
//static uint8_t Attitude_ReadAndCalc(void) {
//    // === 强制赋值测试（验证函数是否被调用）===
//    g_attitude.roll_angle  = 12.345f;
//    g_attitude.pitch_angle = 67.890f;
//    g_attitude.yaw_angle   = 11.111f;
//    return 0;  // 直接返回，跳过后续所有逻辑
//}

//测试使用/************************** 全局变量 **************************/
//volatile SensorData_T g_sensor[SENSOR_NUM];
//volatile PositionData_T g_position;
//volatile AttitudeData_T g_attitude;

//专门用于 Keil 仿真的调试变量 (实时查看滤波前后对比)
volatile float debug_raw_x = 0;   // 滤波前原始 X
volatile float debug_raw_y = 0;   // 滤波前原始 Y
volatile float debug_raw_z = 0;   // 滤波前原始 Z

volatile float debug_filter_x = 0; // 滤波后平滑 X
volatile float debug_filter_y = 0; // 滤波后平滑 Y
volatile float debug_filter_z = 0; // 滤波后平滑 Z

/************************** 3D坐标计算（Double 高精度2026.4.1） **************************/
////测试使用
//int32_t id1_length;
//int32_t id2_length;
//int32_t id3_length;
static uint8_t Position_Calc(void) {
    
    double r1 = (double)g_sensor[0].length_total; 
    double r2 = (double)g_sensor[1].length_total; 
    double r3 = (double)g_sensor[2].length_total; 
	
//    float r1 = g_sensor[0].length_total;
//    float r2 = g_sensor[1].length_total;
//    float r3 = g_sensor[2].length_total;
//	  
//    id1_length = r1;
//    id2_length = r2;
//    id3_length = r3;
	
////test begin --------------------------------------------20261022
//    const double L = 140.0;
//    const double SQRT3_VAL = 1.7320508075688772;  // 高精度
//    
//    double y_raw = (r3 * r3 - r2 * r2) / (2.0 * L);

//    double numerator_x = 2.0 * r1 * r1 - r2 * r2 - r3 * r3 - L * L;
//    double denominator_x = 2.0 * SQRT3_VAL * L;
//    double x_raw = numerator_x / denominator_x;

//    double term_y = y_raw - (L / 2.0);
//    double z2_sq = r2 * r2 - x_raw * x_raw - term_y * term_y;
////test end ------------------------------------------------------
		const double dx = (double)ANCHOR_DX;
		const double dy = (double)ANCHOR_DY;
		const double dz = (double)ANCHOR_DZ;

		/* y: (y+dz)^2 - (y-dy)^2 = r3^2 - r2^2 */
		double y_raw = (r3 * r3 - r2 * r2 - dz * dz + dy * dy)
									 / (2.0 * (dy + dz));

		/* x: (x+dx)^2 - x^2 - [(y-dy)^2 - y^2] = r1^2 - r2^2 */
		double x_raw = (r1 * r1 - r2 * r2 - dx * dx + dy * dy
										- 2.0 * y_raw * dy) / (2.0 * dx);

		double term_y = y_raw - dy;
		double z2_sq = r2 * r2 - x_raw * x_raw - term_y * term_y;

    // 容错保护
    if (z2_sq < 0.0) {
        return 1; // 物理异常点丢弃
    }
    
    double z_raw = sqrt(z2_sq);

    // ---------------------------------------------------
    // 4. 滑动平均滤波 (全 Double 运算)
    // ---------------------------------------------------
    // 缓冲数组升级为 double，防止存放时丢失精度
    static double buf_x[FILTER_WINDOW] = {0};
    static double buf_y[FILTER_WINDOW] = {0};
    static double buf_z[FILTER_WINDOW] = {0};
    static double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
    static uint16_t idx = 0, count = 0;
    static uint8_t is_filled = 0;
    
    if (is_filled) {
        sum_x -= buf_x[idx];
        sum_y -= buf_y[idx];
        sum_z -= buf_z[idx];
        
        buf_x[idx] = x_raw;
        buf_y[idx] = y_raw;
        buf_z[idx] = z_raw;
        
        sum_x += x_raw;
        sum_y += y_raw;
        sum_z += z_raw;
    } else {
        buf_x[idx] = x_raw;
        buf_y[idx] = y_raw;
        buf_z[idx] = z_raw;
        
        sum_x += x_raw;
        sum_y += y_raw;
        sum_z += z_raw;
        
        count++;
        if (count >= FILTER_WINDOW) {
            is_filled = 1;
        }
    }
    
    idx++; 
    
    // 定期重新累加，消灭任何残存的 double 漂移
    if (idx >= FILTER_WINDOW) {
        idx = 0;
        sum_x = 0.0; sum_y = 0.0; sum_z = 0.0;
        for (int k = 0; k < FILTER_WINDOW; k++) {
            sum_x += buf_x[k];
            sum_y += buf_y[k];
            sum_z += buf_z[k];
        }
    }

    // 计算平均值
    double divisor = is_filled ? (double)FILTER_WINDOW : (double)count;
    double avg_x = sum_x / divisor;
    double avg_y = sum_y / divisor;
    double avg_z = sum_z / divisor;

    // ---------------------------------------------------
    // 5. Y 轴多项式补偿 & 强制转换回 float 输出
    // ---------------------------------------------------
    // X, Z 直接转回 float 输出给全局变量
    g_position.px = (float)avg_x;
    g_position.pz = (float)avg_z;

    // Y轴 S曲线补偿 
//    double u = avg_y / 1000.0; 
//    
//    // 重新拟合需修改
//		//初版
//    const double C3 = -68.4;     
//    const double C2 = -12.5;     
//    const double C1 = 1060.0;    
//    const double C0 = 2.5;   

//2026.7.8 滁州 测试版本
//    const double C3 = 12.52166;     
//    const double C2 = 3.99272;     
//    const double C1 = 979.7675;    
//    const double C0 = 29.818; 
//    const double C3 = 40.9960;     
//    const double C2 = 6.4287;     
//    const double C1 = 1003.6744;    
//    const double C0 = -19.5312;    
 
//    // 多项式求值   每台新机需要重新取点做补偿
//    double comp_y = ((C3 * u + C2) * u + C1) * u + C0;
    
//    g_position.py = (float)comp_y;
    g_position.py = (float)avg_y;
    g_position.calc_ok = 1;
 
    return 0;
}

/**************************FPGA坐标回传（按0.1mm单位写32位数据）**************************/
//测试使用  
//int32_t px_01mm111;
//int32_t py_01mm111;
//int32_t pz_01mm111;
static uint8_t FPGA_WritePosition(void) {
    // 使用有符号整型转换,传输0.1mm单位
    int32_t px_01mm = (int32_t)(g_position.px * 10.0f);
    int32_t py_01mm = (int32_t)(g_position.py * 10.0f);
    int32_t pz_01mm = (int32_t)(g_position.pz * 10.0f);
//	px_01mm111 = px_01mm;
//	py_01mm111 = py_01mm;
//	pz_01mm111 = pz_01mm;
    //强制转换指针类型写入 (利用补码特性)
    fmc_write_halfword(0x00, (uint16_t)(px_01mm & 0xFFFF)); 
    fmc_write_halfword(0x01, (uint16_t)((px_01mm >> 16) & 0xFFFF));
    
    fmc_write_halfword(0x02, (uint16_t)(py_01mm & 0xFFFF));
    fmc_write_halfword(0x03, (uint16_t)((py_01mm >> 16) & 0xFFFF));
    
    fmc_write_halfword(0x04, (uint16_t)(pz_01mm & 0xFFFF));
    fmc_write_halfword(0x05, (uint16_t)((pz_01mm >> 16) & 0xFFFF));
 

    return 0;
}
/************************** 回传FPGA角度 **************************/
 /* 
       范围检查：
       Roll/Yaw: ±180.00 -> ±18000 
       Pitch:    ±90.00  -> ±9000  
 */
static uint8_t FPGA_WriteAttitude(void) {
	
//    fmc_write_halfword(FPGA_ADDR_ROLL_WRITE,  0x1234);   // 0x06
//    fmc_write_halfword(FPGA_ADDR_PITCH_WRITE, 0x5678);   // 0x07
//    fmc_write_halfword(FPGA_ADDR_YAW_WRITE,   0x11FF);   // 0x08
//    //临时变量计算 (防止中间计算溢出)
    int32_t r_int = (int32_t)(g_attitude.roll_angle * 100.0f);
    int32_t p_int = (int32_t)(g_attitude.pitch_angle * 100.0f);
    int32_t y_int = (int32_t)(g_attitude.yaw_angle * 100.0f);
	    
	  
    // 限幅保护 (防止传感器故障输出类似 181.0度 导致溢出)
    
    if (r_int > 30000) r_int = 30000;  else if (r_int < -30000) r_int = -30000;
    if (p_int > 30000) p_int = 30000;  else if (p_int < -30000) p_int = -30000;
    if (y_int > 30000) y_int = 30000;  else if (y_int < -30000) y_int = -30000;
    
    // 写入FPGA 
    fmc_write_halfword(FPGA_ADDR_ROLL_WRITE,  (uint16_t)r_int);
    fmc_write_halfword(FPGA_ADDR_PITCH_WRITE, (uint16_t)p_int);
    fmc_write_halfword(FPGA_ADDR_YAW_WRITE,   (uint16_t)y_int);
    
   	return 0;

// 临时：直接读 0x2C/0x2D 原始值，回传到 0x06/0x07
//    uint16_t lo = fmc_read_halfword(0x2C);
//    uint16_t hi = fmc_read_halfword(0x2D);
//    fmc_write_halfword(FPGA_ADDR_ROLL_WRITE,  lo);   // 0x06 ← roll 原始低16
//    fmc_write_halfword(FPGA_ADDR_PITCH_WRITE, hi);   // 0x07 ← roll 原始高16
//    fmc_write_halfword(FPGA_ADDR_YAW_WRITE,   0x00); // 0x08
    return 0;

}
/************************** 回传FPGA线长 **************************/

static uint8_t FPGA_WriteLength(void) {
    // 线长 0.1mm 单位，uint16 无符号（最大 6553.5mm）
    uint16_t l1 = (uint16_t)(g_sensor[0].length * 10.0f);   // 出线长度；若想传总线长改 length_total
    uint16_t l2 = (uint16_t)(g_sensor[1].length * 10.0f);
    uint16_t l3 = (uint16_t)(g_sensor[2].length * 10.0f);
    fmc_write_halfword(FPGA_ADDR_LEN1_WRITE, l1);
    fmc_write_halfword(FPGA_ADDR_LEN2_WRITE, l2);
    fmc_write_halfword(FPGA_ADDR_LEN3_WRITE, l3);
//	  uint16_t l1 = 0x1234;
//    uint16_t l2 = 0x5678;
//    uint16_t l3 = 0x9ABC;

//    fmc_write_halfword(FPGA_ADDR_LEN1_WRITE, l1);   // 0x09
//    fmc_write_halfword(FPGA_ADDR_LEN2_WRITE, l2);   // 0x0A
//    fmc_write_halfword(FPGA_ADDR_LEN3_WRITE, l3);   // 0x0B
    return 0;
}

// 定时器中断服务函数
void TIMER2_IRQHandler(void) {
    if (timer_interrupt_flag_get(TIMER_DEV, TIMER_INT_FLAG_UP) != RESET) {
        uint8_t err_flag = 0;
        uint8_t i;

        g_position.calc_ok = 0;

        Attitude_ReadAndCalc();
        FPGA_WriteAttitude();

        for (i = 0; i < SENSOR_NUM; i++) {
            if (Sensor_CalcLength(i) != 0) {
                err_flag = 1;
            }
        }
				
        FPGA_WriteLength();   // 线长算完立即回写 FPGA
        if (!err_flag) {
            if (Position_Calc() == 0) {
                if (FPGA_WritePosition() == 0) {
                    g_position.calc_ok = 1;
                }
            }
        }
        timer_interrupt_flag_clear(TIMER_DEV, TIMER_INT_FLAG_UP);
    }
}


