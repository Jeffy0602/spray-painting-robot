// /**
//  * @file fmc_test_example.c
//  * @brief FMC并行总线测试示例程序
//  * @author Your Name
//  * @date 2025-11-25
//  */

// #include "fmc_parallel.h"
// #include <stdio.h>

// /**
//  * @brief FMC简单测试函数
//  */
// void simple_fmc_test(void)
// {
//     printf("\r\n=== FMC简单测试 ===\r\n");
    
//     // 测试数据
//     uint16_t test_values[] = {0x0000, 0x5555, 0xAAAA, 0xFFFF, 0x1234, 0xABCD};
//     uint32_t test_count = sizeof(test_values) / sizeof(test_values[0]);
    
//     for(uint32_t i = 0; i < test_count; i++)
//     {
//         // 写入测试数据
//         fmc_write_halfword(i, test_values[i]);
        
//         // 读取并验证
//         uint16_t read_value = fmc_read_halfword(i);
        
//         if(read_value == test_values[i])
//         {
//             printf("地址0x%04X: 写入0x%04X, 读取0x%04X - 通过\r\n", 
//                    (unsigned int)i, test_values[i], read_value);
//         }
//         else
//         {
//             printf("地址0x%04X: 写入0x%04X, 读取0x%04X - 失败!\r\n", 
//                    (unsigned int)i, test_values[i], read_value);
//         }
//     }
// }

// /**
//  * @brief FPGA交互测试
//  */
// void fpga_interaction_test(void)
// {
//     printf("\r\n=== FPGA交互测试 ===\r\n");
    
//     // 获取FPGA版本信息
//     uint16_t version = fpga_get_version();
//     printf("FPGA版本: 0x%04X\r\n", version);
    
//     // 检查FPGA状态
//     if(fpga_is_ready())
//     {
//         printf("FPGA状态: 就绪\r\n");
        
//         // 发送测试数据
//         for(uint16_t i = 0; i < 5; i++)
//         {
//             uint16_t send_data = 0x1000 + i;
//             fpga_write_data(send_data);
            
//             delay_ms(10);
            
//             uint16_t recv_data = fpga_read_data();
//             printf("发送: 0x%04X, 接收: 0x%04X\r\n", send_data, recv_data);
            
//             delay_ms(100);
//         }
//     }
//     else
//     {
//         printf("FPGA状态: 未就绪\r\n");
        
//         // 尝试复位FPGA
//         printf("尝试复位FPGA...\r\n");
//         fpga_reset();
//         delay_ms(100);
        
//         if(fpga_is_ready())
//         {
//             printf("FPGA复位成功\r\n");
//         }
//         else
//         {
//             printf("FPGA复位失败\r\n");
//         }
//     }
// }

// /**
//  * @brief 连续性测试
//  */
// void continuity_test(void)
// {
//     printf("\r\n=== 连续性测试 ===\r\n");
    
//     uint32_t success_count = 0;
//     uint32_t total_count = 100;
    
//     for(uint32_t i = 0; i < total_count; i++)
//     {
//         uint16_t test_data = (uint16_t)(0x1000 + i);
//         uint32_t test_addr = i % 0x1000;  // 限制地址范围
        
//         // 写入
//         fmc_write_halfword(test_addr, test_data);
        
//         // 读取
//         uint16_t read_data = fmc_read_halfword(test_addr);
        
//         // 验证
//         if(read_data == test_data)
//         {
//             success_count++;
//         }
//         else
//         {
//             printf("测试%d失败: 地址0x%04X, 期望0x%04X, 实际0x%04X\r\n", 
//                    (unsigned int)i, (unsigned int)test_addr, test_data, read_data);
//         }
        
//         // 每10次测试显示进度
//         if((i + 1) % 10 == 0)
//         {
//             printf("已完成 %d/%d 测试\r\n", (unsigned int)(i + 1), (unsigned int)total_count);
//         }
//     }
    
//     printf("连续性测试结果: %d/%d 通过 (成功率: %.1f%%)\r\n", 
//            (unsigned int)success_count, (unsigned int)total_count, 
//            (float)success_count * 100.0f / total_count);
// }

// /**
//  * @brief 性能测试
//  */
// void performance_test(void)
// {
//     printf("\r\n=== 性能测试 ===\r\n");
    
//     uint32_t test_size = 1000;  // 测试数据大小
//     uint16_t *write_buffer = (uint16_t*)malloc(test_size * sizeof(uint16_t));
//     uint16_t *read_buffer = (uint16_t*)malloc(test_size * sizeof(uint16_t));
    
//     if(write_buffer == NULL || read_buffer == NULL)
//     {
//         printf("内存分配失败\r\n");
//         if(write_buffer) free(write_buffer);
//         if(read_buffer) free(read_buffer);
//         return;
//     }
    
//     // 准备测试数据
//     for(uint32_t i = 0; i < test_size; i++)
//     {
//         write_buffer[i] = (uint16_t)(0x2000 + i);
//     }
    
//     // 测试批量写入性能
//     uint32_t start_time = systick_1ms_get();
//     fmc_write_buffer(0x2000, write_buffer, test_size);
//     uint32_t write_time = systick_1ms_get() - start_time;
    
//     // 测试批量读取性能
//     start_time = systick_1ms_get();
//     fmc_read_buffer(0x2000, read_buffer, test_size);
//     uint32_t read_time = systick_1ms_get() - start_time;
    
//     // 验证数据正确性
//     uint32_t error_count = 0;
//     for(uint32_t i = 0; i < test_size; i++)
//     {
//         if(write_buffer[i] != read_buffer[i])
//         {
//             error_count++;
//         }
//     }
    
//     // 显示结果
//     printf("数据大小: %d 个半字 (%d 字节)\r\n", 
//            (unsigned int)test_size, (unsigned int)(test_size * 2));
//     printf("写入时间: %d ms (%.1f KB/s)\r\n", 
//            (unsigned int)write_time, 
//            (float)(test_size * 2) / write_time);
//     printf("读取时间: %d ms (%.1f KB/s)\r\n", 
//            (unsigned int)read_time, 
//            (float)(test_size * 2) / read_time);
//     printf("数据错误: %d 个\r\n", (unsigned int)error_count);
    
//     free(write_buffer);
//     free(read_buffer);
// }

// /**
//  * @brief 主测试函数
//  */
// void run_all_tests(void)
// {
//     printf("\r\n========================================\r\n");
//     printf("          FMC并行总线测试程序\r\n");
//     printf("========================================\r\n");
    
//     // 1. 简单读写测试
//     simple_fmc_test();
    
//     // 2. FPGA交互测试
//     fpga_interaction_test();
//     // 3. 连续性测试
//     continuity_test();
    
//     // 4. 性能测试
//     performance_test();

//     // 测试完成指示
//     for(int i = 0; i < 6; i++)
//     {
//         delay_ms(200);
//     }
// }

// /**
//  * @brief 交互式测试菜单
//  */
// void interactive_test_menu(void)
// {

// }
