#include "pull_wire_position.h"
#include "gd32f4xx_exmc.h"
#include "gd32f4xx_gpio.h"
#include "gd32f4xx_rcu.h"
#include <stdint.h> // 确保包含此头文件
#include <math.h>

/**************************全局变量定义**************************/
static SensorData_T g_sensor[SENSOR_NUM];
static PositionData_T g_position;

/**************************EXMC初始化函数**************************/
void EXMC_Init(void) {
    exmc_norsram_parameter_struct exmc_norsram_init;
    exmc_norsram_timing_parameter_struct exmc_timing_init;
    uint8_t i; // 在循环外声明变量

    rcu_periph_clock_enable(RCU_EXMC);
    rcu_periph_clock_enable(RCU_GPIOD);
    rcu_periph_clock_enable(RCU_GPIOE);
    rcu_periph_clock_enable(RCU_GPIOF);
    rcu_periph_clock_enable(RCU_GPIOG);

    // 数据总线 D0-D15
    gpio_mode_set(GPIOD, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5 |
                  GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_14 | GPIO_PIN_15);
    gpio_output_options_set(GPIOD, GPIO_OTYPE_PP, GPIO_OSPEED_MAX, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5 |
                           GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_14 | GPIO_PIN_15);
    gpio_af_set(GPIOD, GPIO_AF_12, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5 | 
                GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_14 | GPIO_PIN_15);

    gpio_mode_set(GPIOE, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 |
                  GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    gpio_output_options_set(GPIOE, GPIO_OTYPE_PP, GPIO_OSPEED_MAX, GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 |
                           GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    gpio_af_set(GPIOE, GPIO_AF_12, GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | 
                GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);

    // 地址总线 A0-A15
    gpio_mode_set(GPIOF, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
                  GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    gpio_output_options_set(GPIOF, GPIO_OTYPE_PP, GPIO_OSPEED_MAX, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
                           GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    gpio_af_set(GPIOF, GPIO_AF_12, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | 
                GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);

    gpio_mode_set(GPIOG, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
                  GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_9);
    gpio_output_options_set(GPIOG, GPIO_OTYPE_PP, GPIO_OSPEED_MAX, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
                           GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_9);
    gpio_af_set(GPIOG, GPIO_AF_12, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | 
                GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_9);

    // 配置EXMC
    exmc_norsram_struct_para_init(&exmc_norsram_init); // 初始化函数
    exmc_norsram_init.norsram_region = EXMC_BANK0_NORSRAM_REGION1;
    exmc_norsram_init.address_data_mux = DISABLE;
    exmc_norsram_init.memory_type = EXMC_MEMORY_TYPE_SRAM;
    exmc_norsram_init.databus_width = EXMC_NOR_DATABUS_WIDTH_16B;
    exmc_norsram_init.burst_mode = DISABLE;
    exmc_norsram_init.nwait_polarity = EXMC_NWAIT_POLARITY_LOW;
    exmc_norsram_init.wrap_burst_mode = DISABLE;
    exmc_norsram_init.nwait_config = EXMC_NWAIT_CONFIG_BEFORE;
    exmc_norsram_init.memory_write = ENABLE;
    exmc_norsram_init.nwait_signal = DISABLE;
    exmc_norsram_init.extended_mode = DISABLE;
    exmc_norsram_init.asyn_wait = DISABLE;
    exmc_norsram_init.write_mode = EXMC_ASYN_WRITE;

    exmc_timing_init.asyn_address_setuptime = EXMC_ADDR_SETUP;
    exmc_timing_init.asyn_address_holdtime = EXMC_ADDR_HOLD;
    exmc_timing_init.asyn_data_setuptime = EXMC_DATA_SETUP;
    exmc_timing_init.bus_latency = 0;
    exmc_timing_init.syn_clk_division = EXMC_SYN_CLOCK_RATIO_DISABLE;
    exmc_timing_init.syn_data_latency = EXMC_DATALAT_2_CLK;
    exmc_timing_init.asyn_access_mode = EXMC_ACCESS_MODE_A;

    exmc_norsram_init.read_write_timing = &exmc_timing_init;
    exmc_norsram_init.write_timing = &exmc_timing_init;

   // exmc_norsram_config(&exmc_norsram_init); // 使用正确的配置函数
    exmc_norsram_enable(EXMC_BANK0_NORSRAM_REGION1);
}

/**************************100Hz定时器初始化函数**************************/
void Timer_100Hz_Init(void) {
    timer_parameter_struct timer_initpara;

    rcu_periph_clock_enable(TIMER_CLK);
    nvic_irq_enable(TIMER_IRQn, TIMER_PRIORITY, 0);

    timer_deinit(TIMER_DEV);
    timer_struct_para_init(&timer_initpara);
    timer_initpara.prescaler = 1679;
    timer_initpara.alignedmode = TIMER_COUNTER_EDGE;
    timer_initpara.counterdirection = TIMER_COUNTER_UP;
    timer_initpara.period = 999;
    timer_initpara.clockdivision = TIMER_CKDIV_DIV1;
    timer_initpara.repetitioncounter = 0;
    timer_init(TIMER_DEV, &timer_initpara);

    timer_interrupt_enable(TIMER_DEV, TIMER_INT_UP);
    timer_enable(TIMER_DEV);
}

uint8_t Sensor_CalibrateBase(void) {
    uint8_t i; // 在循环外声明变量
    for (i = 0; i < SENSOR_NUM; i++) {
        g_sensor[i].code_base = FPGA_ReadSensorCode(i);
        if (g_sensor[i].code_base >= MAX_VALID_CODE || g_sensor[i].code_base == 0xFFFFFFFF) {
            return 1;
        }
    }
    return 0;
}

static uint32_t FPGA_ReadSensorCode(uint8_t sensor_idx) {
    if (sensor_idx >= SENSOR_NUM) return 0xFFFFFFFF;

    uint16_t code_l = *(volatile uint16_t *)(EXMC_FPGA_BASE_ADDR + FPGA_ADDR_SENSOR(sensor_idx));
    uint16_t code_h = *(volatile uint16_t *)(EXMC_FPGA_BASE_ADDR + FPGA_ADDR_SENSOR(sensor_idx) + 1);

    return ((uint32_t)code_h << 16) | code_l;
}

static uint8_t Sensor_CalcLength(uint8_t sensor_idx) {
    g_sensor[sensor_idx].code_raw = FPGA_ReadSensorCode(sensor_idx);
    if (g_sensor[sensor_idx].code_raw >= MAX_VALID_CODE || g_sensor[sensor_idx].code_raw == 0xFFFFFFFF) {
        return 1;
    }

    uint32_t code_diff = g_sensor[sensor_idx].code_raw - g_sensor[sensor_idx].code_base;
    g_sensor[sensor_idx].length = (float)code_diff * PULLEY_PER_CODE;

    if (g_sensor[sensor_idx].length < 0.0f || g_sensor[sensor_idx].length > 7000.0f) {
        return 1;
    }
    return 0;
}

static uint8_t Position_Calc(void) {
    float L1 = g_sensor[0].length;
    float L2 = g_sensor[1].length;
    float L3 = g_sensor[2].length;

    g_position.pz = 0.0f;
     
    float A = 2 * (SENSOR2_X - SENSOR1_X);
    float B = 2 * (SENSOR2_Y - SENSOR1_Y);
    float D = (L1*L1 - L2*L2) + (SENSOR2_X*SENSOR2_X - SENSOR1_X*SENSOR1_X) + (SENSOR2_Y*SENSOR2_Y - SENSOR1_Y*SENSOR1_Y);
    float E = 2 * (SENSOR3_X - SENSOR2_X);
    float F = 2 * (SENSOR3_Y - SENSOR2_Y);
    float H = (L2*L2 - L3*L3) + (SENSOR3_X*SENSOR3_X - SENSOR2_X*SENSOR2_X) + (SENSOR3_Y*SENSOR3_Y - SENSOR2_Y*SENSOR2_Y);
  
    float denominator = A * F - B * E;
    if (fabs(denominator) < 1e-6f) return 1;

    g_position.px = (D * F - B * H) / denominator;
    g_position.py = (A * H - D * E) / denominator;

    float verify = powf(g_position.px - SENSOR1_X, 2) + powf(g_position.py - SENSOR1_Y, 2);
    if (fabs(verify - L1*L1) > 1.0f) return 1;

    g_position.px_01mm = (uint16_t)(g_position.px * COORD_SCALE);
    g_position.py_01mm = (uint16_t)(g_position.py * COORD_SCALE);
    g_position.pz_01mm = (uint16_t)(g_position.pz * COORD_SCALE);

    g_position.calc_ok = 1;
    return 0;
}


static uint8_t FPGA_WritePosition(void) {
    if (!g_position.calc_ok) return 1;

    if (g_position.px_01mm > 70000 || g_position.py_01mm > 70000 || g_position.pz_01mm > 70000) {
        return 1;
    }
    
    *(volatile uint16_t *)(EXMC_FPGA_BASE_ADDR + FPGA_ADDR_POS(0)) = g_position.px_01mm;
    *(volatile uint16_t *)(EXMC_FPGA_BASE_ADDR + FPGA_ADDR_POS(0) + 1) = 0;
    *(volatile uint16_t *)(EXMC_FPGA_BASE_ADDR + FPGA_ADDR_POS(1)) = g_position.py_01mm;
    *(volatile uint16_t *)(EXMC_FPGA_BASE_ADDR + FPGA_ADDR_POS(1) + 1) = 0;
    *(volatile uint16_t *)(EXMC_FPGA_BASE_ADDR + FPGA_ADDR_POS(2)) = g_position.pz_01mm;
    *(volatile uint16_t *)(EXMC_FPGA_BASE_ADDR + FPGA_ADDR_POS(2) + 1) = 0;
    return 0;
}

static uint8_t FPGA_WriteAttitude(void) {

    // 1. 临时变量计算 ( 防止中间计算溢出)
    int32_t r_int = (int32_t)(g_attitude.roll_angle * 100.0f);
    int32_t p_int = (int32_t)(g_attitude.pitch_angle * 100.0f);
    int32_t y_int = (int32_t)(g_attitude.yaw_angle * 100.0f);

    // 2. 限幅保护 (防止传感器故障输出类似 181.0度 导致溢出)
    // 虽然物理量程是180，但传感器偶尔会有噪声
    if (r_int > 30000) r_int = 30000;  else if (r_int < -30000) r_int = -30000;
    if (p_int > 30000) p_int = 30000;  else if (p_int < -30000) p_int = -30000;
    if (y_int > 30000) y_int = 30000;  else if (y_int < -30000) y_int = -30000;
   
    // 3. 写入 FPGA (转换为 int16_t 发送)
    fmc_write_halfword(FPGA_ADDR_ROLL_WRITE,  (uint16_t)r_int);
    fmc_write_halfword(FPGA_ADDR_PITCH_WRITE, (uint16_t)p_int);
    fmc_write_halfword(FPGA_ADDR_YAW_WRITE,   (uint16_t)y_int);

    return 0;
}

void TIMER2_IRQHandler(void) {
    if (timer_interrupt_flag_get(TIMER_DEV, TIMER_INT_FLAG_UP) != RESET) {
        uint8_t err_flag = 0;
        uint8_t i; // 在循环外声明变量

        for (i = 0; i < SENSOR_NUM; i++) {
            if (Sensor_CalcLength(i) != 0) {
                err_flag = 1;
                break;
            }
        }
        if (!err_flag) {
            if (Position_Calc() == 0) {
                FPGA_WritePosition();
            }
        }

        timer_interrupt_flag_clear(TIMER_DEV, TIMER_INT_FLAG_UP);
        g_position.calc_ok = 0;
    }
}
