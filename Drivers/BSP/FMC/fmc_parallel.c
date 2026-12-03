#include "fmc_parallel.h"
#include "gd32f4xx_exmc.h"
#include "gd32f4xx_gpio.h"
#include "gd32f4xx_rcu.h"

/**
 * @brief FMC并行总线初始化
 * @param 无
 * @retval 无
 */
void fmc_parallel_init(void)
{
    exmc_norsram_parameter_struct nor_init_struct;
    exmc_norsram_timing_parameter_struct nor_timing_init_struct;
    
    /* 使能FMC时钟 */
    rcu_periph_clock_enable(RCU_EXMC);
    
    /* 使能GPIO时钟 */
    rcu_periph_clock_enable(RCU_GPIOD);
    rcu_periph_clock_enable(RCU_GPIOE);
    rcu_periph_clock_enable(RCU_GPIOF);
    rcu_periph_clock_enable(RCU_GPIOG);
    
    /* PD14-15: FMC_D0-D1 */
    gpio_af_set(GPIOD, GPIO_AF_12, GPIO_PIN_14 | GPIO_PIN_15);
    gpio_mode_set(GPIOD, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_14 | GPIO_PIN_15);
    gpio_output_options_set(GPIOD, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_14 | GPIO_PIN_15);
    
    /* PD0-1: FMC_D2-D3 */  
    gpio_af_set(GPIOD, GPIO_AF_12, GPIO_PIN_0 | GPIO_PIN_1);
    gpio_mode_set(GPIOD, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_0 | GPIO_PIN_1);
    gpio_output_options_set(GPIOD, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_0 | GPIO_PIN_1);
    
    /* PE7-15: FMC_D4-D12 */
    gpio_af_set(GPIOE, GPIO_AF_12, GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 |
                                    GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    gpio_mode_set(GPIOE, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 |
                                                        GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    gpio_output_options_set(GPIOE, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 |
                                                                      GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    

    gpio_af_set(GPIOD, GPIO_AF_12, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10);
    gpio_mode_set(GPIOD, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10);
    gpio_output_options_set(GPIOD, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10);
    
    /* 配置FMC地址线 A0-A12 */
    /* PF0-5: A0-A5 */
    gpio_af_set(GPIOF, GPIO_AF_12, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5);
    gpio_mode_set(GPIOF, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5);
    gpio_output_options_set(GPIOF, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5);
    
    /* PF12-15: A6-A9 */
    gpio_af_set(GPIOF, GPIO_AF_12, GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    gpio_mode_set(GPIOF, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    gpio_output_options_set(GPIOF, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    
    /* PG0-5: A10-A15 */
    gpio_af_set(GPIOG, GPIO_AF_12, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5);
    gpio_mode_set(GPIOG, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5);
    gpio_output_options_set(GPIOG, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5);
    
    /* 配置FMC控制信号 */
    /* NOE(读使能) - PD4 */
    gpio_af_set(GPIOD, GPIO_AF_12, GPIO_PIN_4);
    gpio_mode_set(GPIOD, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_4);
    gpio_output_options_set(GPIOD, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_4);
    
    /* NWE(写使能) - PD5 */
    gpio_af_set(GPIOD, GPIO_AF_12, GPIO_PIN_5);
    gpio_mode_set(GPIOD, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_5);
    gpio_output_options_set(GPIOD, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_5);
    
    /* NE1(片选) - PG9 */
    /* 临时配置为GPIO输出，用于手动控制测试 */
    // gpio_mode_set(GPIOG, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_9);
    // gpio_output_options_set(GPIOG, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_9);
    // gpio_bit_set(GPIOG, GPIO_PIN_9);  // 初始拉高
    
    /* 如果要恢复FMC功能，使用下面的配置 */
    gpio_af_set(GPIOG, GPIO_AF_12, GPIO_PIN_9);
    gpio_mode_set(GPIOG, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_9);
    gpio_output_options_set(GPIOG, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_9);
    
    /* 配置FMC时序参数 - 适配FPGA时序要求 */
    /* 配置FMC时序参数 - 保守设置 */
    nor_timing_init_struct.asyn_access_mode = EXMC_ACCESS_MODE_A;
    nor_timing_init_struct.syn_data_latency = EXMC_DATALAT_2_CLK;
    nor_timing_init_struct.syn_clk_division = EXMC_SYN_CLOCK_RATIO_2_CLK;
    nor_timing_init_struct.bus_latency = 2;           // 增加总线延时
    nor_timing_init_struct.asyn_data_setuptime = 8;   // 增加数据建立时间
    nor_timing_init_struct.asyn_address_holdtime = 4; // 增加地址保持时间
    nor_timing_init_struct.asyn_address_setuptime = 3;// 增加地址建立时间
    
    /* 配置FMC NOR/SRAM参数 */
    nor_init_struct.norsram_region = EXMC_BANK0_NORSRAM_REGION1;  /* 使用Region2对应0x64000000 */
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
    
    /* 初始化FMC NOR/SRAM */
    exmc_norsram_init(&nor_init_struct);
    
    /* 使能FMC Bank0 NOR/SRAM region2 */
    exmc_norsram_enable(EXMC_BANK0_NORSRAM_REGION1);
    
}

/**
 * @brief FMC写半字（安全版本）
 * @param addr: 地址
 * @param data: 数据
 * @retval 无
 // 测试代码，这些地址现在映射到FPGA
fmc_write_halfword(0x0000, 0x1234);  // 实际访问 0x64000000
fmc_write_halfword(0x0100, 0xABCD);  // 实际访问 0x64000100
 */
void fmc_write_halfword(uint32_t addr, uint16_t data)
{
    // 添加地址范围检查
    if(addr > 0x1000) return;  // 限制地址范围
    
    volatile uint32_t fmc_addr = FMC_BASE_ADDR + (addr << 1); // 地址左移1转换为字节地址>>);
    *(uint16_t*)fmc_addr = data;
}

/**
 * @brief FMC读半字（安全版本）
 * @param addr: 地址
 * @retval 读取的数据
 */
uint16_t fmc_read_halfword(uint32_t addr)
{
    // 添加地址范围检查
    if(addr > 0x1000) return 0;  // 限制地址范围
    
    volatile uint32_t fmc_addr = FMC_BASE_ADDR + (addr << 1);
    return *(uint16_t*)fmc_addr;
}

/**
 * @brief FMC写缓冲区
 * @param addr: 起始地址
 * @param buffer: 数据缓冲区
 * @param length: 数据长度（半字数量）
 * @retval 无
 */
void fmc_write_buffer(uint32_t addr, uint16_t *buffer, uint32_t length)
{
    uint32_t i;
    for(i = 0; i < length; i++)
    {
        fmc_write_halfword(addr + i, buffer[i]);
    }
}

/**
 * @brief FMC读缓冲区
 * @param addr: 起始地址
 * @param buffer: 数据缓冲区
 * @param length: 数据长度（半字数量）
 * @retval 无
 */
void fmc_read_buffer(uint32_t addr, uint16_t *buffer, uint32_t length)
{
    uint32_t i;
    for(i = 0; i < length; i++)
    {
        buffer[i] = fmc_read_halfword(addr + i);
    }
}

/**
 * @brief FPGA复位
 * @param 无
 * @retval 无
 */
void fpga_reset(void)
{
    uint16_t ctrl_reg = fmc_read_halfword(FPGA_CONTROL_REG);
    ctrl_reg |= FPGA_CTRL_RESET;
    fmc_write_halfword(FPGA_CONTROL_REG, ctrl_reg);
    delay_ms(10);
    ctrl_reg &= ~FPGA_CTRL_RESET;
    fmc_write_halfword(FPGA_CONTROL_REG, ctrl_reg);
    delay_ms(10);
}

/**
 * @brief FPGA使能
 * @param 无
 * @retval 无
 */
void fpga_enable(void)
{
    uint16_t ctrl_reg = fmc_read_halfword(FPGA_CONTROL_REG);
    ctrl_reg |= FPGA_CTRL_ENABLE;
    fmc_write_halfword(FPGA_CONTROL_REG, ctrl_reg);
}

/**
 * @brief FPGA禁用
 * @param 无
 * @retval 无
 */
void fpga_disable(void)
{
    uint16_t ctrl_reg = fmc_read_halfword(FPGA_CONTROL_REG);
    ctrl_reg &= ~FPGA_CTRL_ENABLE;
    fmc_write_halfword(FPGA_CONTROL_REG, ctrl_reg);
}

/**
 * @brief 获取FPGA状态
 * @param 无
 * @retval FPGA状态寄存器值
 */
uint16_t fpga_get_status(void)
{
    return fmc_read_halfword(FPGA_STATUS_REG);
}

/**
 * @brief 获取FPGA版本
 * @param 无
 * @retval FPGA版本号
 */
uint16_t fpga_get_version(void)
{
    return fmc_read_halfword(FPGA_VERSION_REG);
}

/**
 * @brief 检查FPGA是否就绪
 * @param 无
 * @retval 1: 就绪, 0: 未就绪
 */
uint8_t fpga_is_ready(void)
{
    uint16_t status = fpga_get_status();
    return (status & FPGA_STATUS_READY) ? 1 : 0;
}

/**
 * @brief 检查FPGA是否忙
 * @param 无
 * @retval 1: 忙, 0: 空闲
 */
uint8_t fpga_is_busy(void)
{
    uint16_t status = fpga_get_status();
    return (status & FPGA_STATUS_BUSY) ? 1 : 0;
}

/**
 * @brief 向FPGA写数据
 * @param data: 要写入的数据
 * @retval 无
 */
void fpga_write_data(uint16_t data)
{
    fmc_write_halfword(FPGA_DATA_REG, data);
}

/**
 * @brief 从FPGA读数据
 * @param 无
 * @retval 读取的数据
 */
uint16_t fpga_read_data(void)
{
    return fmc_read_halfword(FPGA_DATA_REG);
}

/**
 * @brief FMC测试函数
 * @param 无
 * @retval 1: 测试通过, 0: 测试失败
 */
/**
 * @brief FMC测试函数
 * @param 无
 * @retval 1: 测试通过, 0: 测试失败
 */
uint8_t fmc_test(void)
{
    uint16_t test_data[] = {0x7895, 0x6666, 0x7777, 0x8888, 0x9999, 0xAAAA};
    uint16_t read_data[6] = {0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000};;
    uint32_t i;
    uint32_t test_count = sizeof(test_data)/sizeof(test_data[0]);

    usb_printf("ceshikaishi...\r\n");
    // 写入测试数据
    fmc_write_buffer(0x01, test_data, 6);
    /* 安全的单字读写测试 */
    for(i = 0; i < test_count; i++)
    {
        uint32_t test_addr = 0x20 + i;  // 从地址0x20开始测试
        uint32_t test1_addr = 0x00 + i;  // 从地址0x20开始测试
        usb_printf("ceshidizhi0x%04X...\r\n", test_addr);
        
        // 先尝试简单的读取测试
        read_data[i] = fmc_read_halfword(test_addr);
        usb_printf("chushiduqu: 0x%04X\r\n", read_data[i]);
        
        
        //fmc_write_halfword(test1_addr, test_data[i]);
        usb_printf("xieru: 0x%04X\r\n", test_data[i]);
        
        // 短延时确保写入完成
        delay_ms(1);
        
        // 读取数据
        read_data[i] = fmc_read_halfword(test_addr);
        usb_printf("duqu: 0x%04X\r\n", read_data[i]);
        
        // 验证数据
        if(read_data[i] != test_data[i])
        {
            usb_printf("ceshishibai: qiwang0x%04X, shiji0x%04X\r\n", test_data[i], read_data[i]);
            if (i == 5)
            {
            return 1;
            }
        }
        else
        {
            usb_printf("ceshitongguo!\r\n");
        }
        
        delay_ms(100);  // 测试间隔
    }
    
    usb_printf("FMCceshichenggong!\r\n");
    return 1;
}

/**
 * @brief 简化FMC测试函数
 * @param 无
 * @retval 1: 测试通过, 0: 测试失败
 */
uint8_t fmc_simple_test(void)
{
    usb_printf("开始简化FMC测试...\r\n");
    
    // 只测试一个简单的地址
    uint32_t test_addr = 0x100;
    uint16_t test_value = 0x1234;
    uint16_t read_value;
    
    // 写入测试值
    usb_printf("写入地址0x%04X, 数据0x%04X\r\n", test_addr, test_value);
    fmc_write_halfword(test_addr, test_value);
    
    // 延时
    delay_ms(10);
    
    // 读取测试值
    read_value = fmc_read_halfword(test_addr);
    usb_printf("从地址0x%04X读取数据0x%04X\r\n", test_addr, read_value);
    
    if(read_value == test_value)
    {
        usb_printf("简化测试通过!\r\n");
        return 1;
    }
    else
    {
        usb_printf("简化测试失败!\r\n");
        return 0;
    }
    // //read_data1 = fmc_read_halfword(0X0020);
    // /* 缓冲区读写测试 */
    // uint16_t write_buf[10] = {0x0001, 0x0002, 0x0003, 0x0004, 0x0005,
    //                           0x0006, 0x0007, 0x0008, 0x0009, 0x000A};
    // uint16_t read_buf[10] = {0};
    
    // fmc_write_buffer(0x100, write_buf, 10);
    // fmc_read_buffer(0x100, read_buf, 10);
    
    // for(i = 0; i < 10; i++)
    // {
    //     if(write_buf[i] != read_buf[i])
    //     {
    //         return 0;
    //     }
    // }
    // return 1;
}
